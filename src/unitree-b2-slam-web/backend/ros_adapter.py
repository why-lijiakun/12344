import json
import math
import os
import re
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node as RclpyNode

from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from interface.srv import IsValid, PreloadMap, Relocalize, SaveMaps
from nav_msgs.msg import Path as NavPath
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener
from unitree_navigation_msgs.action import NavigateToNode
from unitree_navigation_msgs.msg import LocalizationQuality, NavigationSafetyStatus, SafetyEvent
from unitree_topo_nav.srv import SetTopologyFile

from models import (
    Node,
    Edge,
    Feedback,
    FeedbackStatus,
    SystemState,
    CurrentPosition,
    NavigationConfig,
    NavigationTask,
    TopologyMap,
    MappingConfig,
    RelocalizationConfig,
    PathPoint,
    TopologyTeachConfirm,
    TopologyTeachSession,
    TopologyTeachTarget,
    CompositeNavigationTarget,
    CompositePose,
    CompositeTopology,
    CompositeTopologyCreate,
)
from mapping_process import MappingLaunchConfig, MappingProcessManager
from navigation_goal_guard import goal_is_active
from relocalization_process import RelocalizationLaunchConfig, RelocalizationProcessManager
from navigation_process import NavigationLaunchConfig, NavigationProcessManager
from frontend_visualization import FrontendVisualizationBridge
from map_catalog import MapCatalog
from composite_catalog import CompositeTopologyCatalog
from composite_topology import (
    map_for_node,
    plan_composite_path,
    source_node_name,
    switch_arrival_residual,
    switch_target_anchor_pose,
    transform_pose,
)
from topology_geometry import validate_min_waypoint_distance


_SAFE_MAP_NAME = re.compile(r"^[A-Za-z0-9_.-]+$")
MIN_WAYPOINT_DISTANCE_M = 1.0
COMPOSITE_SWITCH_SETTLE_HOLD_SEC = 2.0
COMPOSITE_SWITCH_SETTLE_TIMEOUT_SEC = 10.0
COMPOSITE_SWITCH_SETTLE_SAMPLE_SEC = 0.20
COMPOSITE_SWITCH_SETTLE_TRANSLATION_M = 0.08
COMPOSITE_SWITCH_SETTLE_YAW_RAD = 0.08
COMPOSITE_SWITCH_TRACKING_HOLD_SEC = 3.0
COMPOSITE_SWITCH_RELOCALIZE_SERVICE_TIMEOUT_SEC = 20.0
COMPOSITE_SWITCH_RELOCALIZE_TIMEOUT_SEC = 30.0
COMPOSITE_SWITCH_MAX_ATTEMPTS = 2
COMPOSITE_SWITCH_MAX_ARRIVAL_RESIDUAL_XY_M = 0.25
COMPOSITE_SWITCH_MAX_ARRIVAL_RESIDUAL_YAW_RAD = math.radians(15.0)
_SAFETY_GLOBAL_STATE_NAMES = {
    0: "NORMAL",
    1: "PROTECTIVE_STOP",
    2: "FAULT_LOCKED",
    3: "RECOVERING",
}
_SAFETY_PHASE_NAMES = {
    0: "INACTIVE",
    1: "STOP_OBSERVE",
    2: "RECOVERY_CHECK",
}
_SAFETY_EVIDENCE_NAMES = {
    0: "UNKNOWN",
    1: "HEALTHY",
    2: "WARNING",
    3: "SUSPECT",
    4: "HARD_FAULT",
    5: "STALE",
}


def _default_ros_setup() -> Path:
    ros_distro = os.getenv("ROS_DISTRO", "humble") or "humble"
    return Path(f"/opt/ros/{ros_distro}/setup.bash")


class ROS2Adapter:
    """
    真实 ROS2 后端适配器。
    FastAPI 路由只通过这个类访问 ROS topic、service、action 和 launch 进程。
    """

    def __init__(self):
        """
        初始化 ROS2 节点、TF、拓扑导航 ActionClient、cmd_vel 发布器。
        """

        # 如果 FastAPI 进程里还没初始化 rclpy，就初始化一次。
        if not rclpy.ok():
            rclpy.init(args=None)

        # 这个节点相当于一个“Web 到 ROS2 的桥接节点”。
        self.node = RclpyNode("slam_web_fastapi_adapter")

        # 使用多线程 executor，避免 FastAPI 请求和 ROS 回调互相阻塞。
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.node)

        # 后台线程持续 spin ROS2 节点。
        # 这样 TF、action callback 等才能正常工作。
        self.spin_thread = threading.Thread(
            target=self.executor.spin,
            daemon=True,
        )
        self.spin_thread.start()

        # 当前系统状态，沿用 models.py 里的枚举。
        self.state = SystemState.IDLE

        # 内存里的拓扑点、边和任务。
        # 第一版先存在内存里，后面可以改成保存 JSON 文件。
        self.nodes: Dict[str, Node] = {}
        self.edges: Dict[str, Edge] = {}
        self.tasks: Dict[str, NavigationTask] = {}
        self.feedback_history: List[Feedback] = []

        # TF 查询：用来查询 map -> body。
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self.node,
            spin_thread=False,
        )

        # 发布 /cmd_vel，用于停止时发 0 速度。
        self.cmd_pub = self.node.create_publisher(Twist, "/cmd_vel", 10)

        # 拓扑示教输出：后续直线控制节点订阅这些 topic。
        self.teach_goal_pub = self.node.create_publisher(PoseStamped, "/slam_web/topology_teach/goal", 10)
        self.teach_path_pub = self.node.create_publisher(NavPath, "/slam_web/topology_teach/path", 10)
        self.teach_state_pub = self.node.create_publisher(String, "/slam_web/topology_teach/state", 10)

        # 自定义拓扑导航 action。
        self.nav_client = ActionClient(
            self.node,
            NavigateToNode,
            "/navigate_to_node",
        )

        # 拓扑导航 safety runtime 状态与事件，用于 Web 展示和故障分类。
        self.navigation_safety: Optional[dict] = None
        self.latest_safety_event: Optional[dict] = None
        self.latest_localization_quality: Optional[dict] = None
        self.localization_quality_history = deque(maxlen=64)
        self.localization_quality_lock = threading.Lock()
        self.bridge_motion_enabled: Optional[bool] = None
        self.safety_status_sub = self.node.create_subscription(
            NavigationSafetyStatus,
            "/topo_nav/safety_status",
            self._safety_status_callback,
            10,
        )
        self.safety_event_sub = self.node.create_subscription(
            SafetyEvent,
            "/topo_nav/safety_event",
            self._safety_event_callback,
            10,
        )
        self.localization_quality_sub = self.node.create_subscription(
            LocalizationQuality,
            "/localizer/quality",
            self._localization_quality_callback,
            10,
        )

        # 保存当前拓扑导航 goal handle，后面 stop 时可以 cancel。
        self.current_goal_handle = None

        # 记录当前和暂停前的拓扑导航目标节点，resume 时可以重新发送 goal。
        self.current_goal_node_name: Optional[str] = None
        self.paused_goal_node_name: Optional[str] = None
        self.active_task_queue: List[str] = []
        self.active_task_loop_nodes: List[str] = []
        self.active_task_loop: bool = False
        self.teach_session: Optional[TopologyTeachSession] = None

        # 记录最后一个航点名，用于后面自动连边，可选。
        self.last_waypoint = ""

        # 项目根目录：用于默认地图保存目录和相对路径解析。
        self.project_root = Path(__file__).resolve().parents[1]

        # 地图目录管理器：前端地图列表、预览、删除和导航选图都走这里。
        self.map_catalog = MapCatalog.from_project_root(self.project_root)
        self.composite_catalog = CompositeTopologyCatalog(self.project_root, self.map_catalog)

        # 默认地图根目录：前端只传 map_name 时会保存到 Web 配置里的 maps 目录。
        self.default_map_root = self.map_catalog.map_root

        # 记录最近一次建图/重定位使用的地图，便于重定位 init 复用。
        self.last_map_name: Optional[str] = None
        self.last_map_dir: Optional[Path] = None
        self.last_map_path: Optional[Path] = None
        self.selected_map_name: Optional[str] = None
        self.selected_map_path: Optional[Path] = None
        self.topology_map_name: Optional[str] = None
        self.topology_path: Optional[Path] = None
        self.active_navigation_map_name: Optional[str] = None
        self.active_navigation_topology_path: Optional[Path] = None
        self.active_localizer_mode: Optional[str] = None
        self.navigation_status: dict = self._empty_navigation_status()
        self.navigation_visual_session_id: Optional[int] = None
        self.composite_navigation: Optional[dict] = None
        self.composite_navigation_lock = threading.Lock()

        # 建图进程管理器：负责 Web 点击后启动/停止 pgo_g1.launch.py。
        source_root = Path(os.getenv("UNITREE_SLAM_SRC_ROOT", str(Path(__file__).resolve().parents[2])))
        self.source_root = source_root
        workspace_setup = Path(os.getenv("UNITREE_SLAM_WS_SETUP", str(source_root.parent / "install" / "setup.bash")))
        ros_setup = Path(os.getenv("UNITREE_ROS_SETUP", str(_default_ros_setup())))
        log_dir = Path(os.getenv("UNITREE_SLAM_LOG_DIR", "/tmp/unitree-b2-slam-web"))
        self.mapping_manager = MappingProcessManager(
            source_root=source_root,
            workspace_setup=workspace_setup,
            ros_setup=ros_setup,
            log_dir=log_dir,
        )

        # 重定位进程管理器：负责 Web 点击后启动/停止 localizer_launch.py。
        self.relocalization_manager = RelocalizationProcessManager(
            source_root=source_root,
            workspace_setup=workspace_setup,
            ros_setup=ros_setup,
            log_dir=log_dir,
        )

        # 导航进程管理器：负责 Web 点击后启动 topo_nav_<robot_profile>.launch.py。
        self.navigation_manager = NavigationProcessManager(
            source_root=source_root,
            workspace_setup=workspace_setup,
            ros_setup=ros_setup,
            log_dir=log_dir,
        )

        # PGO 存图服务：停止建图时调用这个真实 service。
        self.save_maps_client = self.node.create_client(SaveMaps, "/pgo/save_maps")

        # Localizer 重定位服务：设置地图和初始位姿时调用这个真实 service。
        self.relocalize_client = self.node.create_client(Relocalize, "/localizer/relocalize")

        # Localizer 重定位状态检查服务：用于确认 ICP 是否已经锁定。
        self.relocalize_check_client = self.node.create_client(IsValid, "/localizer/relocalize_check")
        self.preload_map_client = self.node.create_client(PreloadMap, "/localizer/preload_map")

        # 自定义拓扑导航运行时服务：发目标前同步最新 topology.json。
        self.topo_set_topology_client = self.node.create_client(SetTopologyFile, "/topo_nav/set_topology_file")

        # 速度桥只控制最终 Unitree 输出，不修改 /cmd_vel 或导航状态。
        self.bridge_motion_enable_client = self.node.create_client(
            SetBool,
            "/cmd_vel_bridge/set_motion_enabled",
        )

        # 前端可视化桥：订阅 FAST-LIO 的 odom/path/viz 点云并提供 HTTP 轮询数据。
        self.frontend_viz = FrontendVisualizationBridge(self.node, tf_buffer=self.tf_buffer)

        self.node.get_logger().info("ROS2Adapter started.")
        self._shutdown_started = False

    # ============================================================
    # 基础工具函数
    # ============================================================

    def _generate_seq(self) -> str:
        """
        生成一个反馈 index。
        FastAPI 路由直接调用它来给每次反馈生成命令号。
        """
        return str(int(time.time() * 1000))

    def _create_feedback(self, seq: str, success: bool, notice: str, details: Optional[dict] = None, record: bool = True) -> Feedback:
        """
        生成统一反馈格式。
        前端已经按照 Feedback 类型来解析。
        record=False 用于纯状态轮询（如重定位“仍在对齐”），避免刷爆 feedback_history。
        """
        feedback = Feedback(
            index=seq,
            feedback=FeedbackStatus.SUCCESS if success else FeedbackStatus.FAILURE,
            state=int(self.state),
            notice=notice,
            details=details,
        )
        if record:
            self.feedback_history.append(feedback)
        return feedback

    @staticmethod
    def _model_to_dict(model) -> dict:
        """
        兼容 Pydantic v1/v2，把模型转成普通 dict。
        """
        if hasattr(model, "model_dump"):
            return model.model_dump(exclude_none=True)
        return model.dict(exclude_none=True)

    @staticmethod
    def _empty_navigation_status() -> dict:
        """
        返回前端可轮询的导航 action 运行态。
        """
        return {
            "active": False,
            "state": "idle",
            "goal_node": None,
            "current_node": None,
            "target_node": None,
            "distance_remaining": None,
            "obstacle_wait_count": 0,
            "message": "",
            "planned_nodes": [],
            "updated_at": None,
        }

    def _set_navigation_status(self, **updates) -> None:
        status = dict(getattr(self, "navigation_status", None) or self._empty_navigation_status())
        status.update(updates)
        status["updated_at"] = datetime.now().isoformat()
        self.navigation_status = status

    @staticmethod
    def _navigation_failure_state_from_message(message: str) -> str:
        if message.startswith("SAFETY_LOCALIZATION_QUALITY"):
            return "localization_lost"
        if message.startswith("SAFETY_LOCALIZATION_DISCONTINUITY"):
            return "localization_lost"
        if message.startswith("SAFETY_ODOM_FAULT"):
            return "odom_fault"
        if message.startswith("SAFETY_LOCALIZATION_JUMP"):
            return "localization_lost"
        if message.startswith("SAFETY_POSE_INCONSISTENT"):
            return "pose_inconsistent"
        if message.startswith("SAFETY_ROUTE_DEVIATION"):
            return "route_deviation"
        if message.startswith("SAFETY_OBSTACLE_BLOCKED"):
            return "obstacle_blocked"
        if message.startswith("SAFETY_OBSTACLE_SENSOR_INVALID"):
            return "obstacle_sensor_invalid"
        if message.startswith("SAFETY_TF_STALE"):
            return "localization_lost"
        if message.startswith("SAFETY_ROBOT_STUCK"):
            return "robot_stuck"
        if message.startswith("SAFETY_COMMAND_TIMEOUT"):
            return "command_timeout"
        if message.startswith("SAFETY_TF_ERROR"):
            return "localization_lost"
        return "failed"

    @staticmethod
    def _safety_status_to_dict(msg) -> dict:
        evidence_values = {
            "Q": int(getattr(msg, "q_state", 0)),
            "C": int(getattr(msg, "c_state", 0)),
            "G": int(getattr(msg, "g_state", 0)),
            "P": int(getattr(msg, "p_state", 0)),
            "O": int(getattr(msg, "o_state", 0)),
            "H": int(getattr(msg, "h_state", 0)),
        }
        global_state = int(getattr(msg, "global_state", 0))
        internal_phase = int(getattr(msg, "internal_phase", 0))
        return {
            "event_id": int(getattr(msg, "event_id", 0)),
            "route_id": int(getattr(msg, "route_id", 0)),
            "segment_index": int(getattr(msg, "segment_index", 0)),
            "global_state": global_state,
            "state": _SAFETY_GLOBAL_STATE_NAMES.get(global_state, f"UNKNOWN_{global_state}"),
            "internal_phase": internal_phase,
            "phase": _SAFETY_PHASE_NAMES.get(internal_phase, f"UNKNOWN_{internal_phase}"),
            "evidence": {
                key: _SAFETY_EVIDENCE_NAMES.get(value, f"UNKNOWN_{value}")
                for key, value in evidence_values.items()
            },
            "evidence_values": evidence_values,
            "speed_scale": float(getattr(msg, "speed_scale", 0.0)),
            "fault_code": str(getattr(msg, "fault_code", "")),
            "reason": str(getattr(msg, "reason", "")),
            "updated_at": datetime.now().isoformat(),
        }

    @classmethod
    def _safety_event_to_dict(cls, msg) -> dict:
        return {
            "event_id": int(getattr(msg, "event_id", 0)),
            "status": cls._safety_status_to_dict(getattr(msg, "status", SimpleNamespace())),
            "trigger_category": int(getattr(msg, "trigger_category", 0)),
            "trigger_level": int(getattr(msg, "trigger_level", 0)),
            "observed_translation": float(getattr(msg, "observed_translation", 0.0)),
            "observed_yaw": float(getattr(msg, "observed_yaw", 0.0)),
            "threshold_translation": float(getattr(msg, "threshold_translation", 0.0)),
            "threshold_yaw": float(getattr(msg, "threshold_yaw", 0.0)),
            "innovation_along": float(getattr(msg, "innovation_along", 0.0)),
            "innovation_cross": float(getattr(msg, "innovation_cross", 0.0)),
            "innovation_yaw": float(getattr(msg, "innovation_yaw", 0.0)),
            "odom_net_translation": float(getattr(msg, "odom_net_translation", 0.0)),
            "odom_cumulative_path": float(getattr(msg, "odom_cumulative_path", 0.0)),
            "odom_net_yaw": float(getattr(msg, "odom_net_yaw", 0.0)),
            "odom_cumulative_yaw": float(getattr(msg, "odom_cumulative_yaw", 0.0)),
            "quality_sequence": int(getattr(msg, "quality_sequence", 0)),
            "recovery_level": int(getattr(msg, "recovery_level", 0)),
            "recovery_result": str(getattr(msg, "recovery_result", "")),
            "updated_at": datetime.now().isoformat(),
        }

    def _safety_status_callback(self, msg) -> None:
        self.navigation_safety = self._safety_status_to_dict(msg)

    def _safety_event_callback(self, msg) -> None:
        self.latest_safety_event = self._safety_event_to_dict(msg)
        self.navigation_safety = self.latest_safety_event["status"]

    def _localization_quality_callback(self, msg) -> None:
        quality = {
            "sequence": int(getattr(msg, "sequence", 0)),
            "mode": int(getattr(msg, "mode", 0)),
            "state": int(getattr(msg, "state", 0)),
            "accepted": bool(getattr(msg, "accepted", False)),
            "consecutive_failures": int(getattr(msg, "consecutive_failures", 0)),
            "consecutive_successes": int(getattr(msg, "consecutive_successes", 0)),
            "reason": str(getattr(msg, "reason", "")),
            "received_at": time.monotonic(),
        }
        with self.localization_quality_lock:
            self.latest_localization_quality = quality
            self.localization_quality_history.append(quality)

    def _begin_navigation_visual_session(self) -> int:
        """为一次业务导航建立实时可视化会话；多点内部 action 复用同一会话。"""
        existing = getattr(self, "navigation_visual_session_id", None)
        if existing is not None:
            return existing
        session_id = self.frontend_viz.begin_navigation_visual_session()
        self.navigation_visual_session_id = session_id
        return session_id

    def _end_navigation_visual_session(self) -> None:
        """结束业务导航会话，导航页不再接收该任务的轨迹或实时点云。"""
        session_id = getattr(self, "navigation_visual_session_id", None)
        if session_id is None:
            return
        self.frontend_viz.end_navigation_visual_session(session_id)
        self.navigation_visual_session_id = None

    def _restart_navigation_visual_session(self) -> int:
        """切换 component map 后建立新基线，避免旧 path/cloud 被新 map TF 重投影。"""
        self._end_navigation_visual_session()
        return self._begin_navigation_visual_session()

    @staticmethod
    def _quat_to_rpy(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
        """
        四元数转 roll/pitch/yaw。
        """
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (w * y - z * x)
        if abs(sinp) >= 1.0:
            pitch = math.copysign(math.pi / 2.0, sinp)
        else:
            pitch = math.asin(sinp)

        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return roll, pitch, yaw

    @staticmethod
    def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
        """
        四元数转 yaw。
        只取平面航向角，适合导航页面显示。
        """
        return ROS2Adapter._quat_to_rpy(x, y, z, w)[2]

    @staticmethod
    def _yaw_to_quat(yaw: float) -> Quaternion:
        """
        yaw 转 geometry_msgs/Quaternion。
        示教目标和可视化 Path 仍使用 PoseStamped，需要四元数 orientation。
        """
        q = Quaternion()
        q.z = math.sin(yaw / 2.0)
        q.w = math.cos(yaw / 2.0)
        return q

    def _publish_zero_cmd(self):
        """
        发布一次零速度。
        注意：真正实机安全最好由 unitree_cmd_vel_bridge 自己也做超时保护。
        """
        msg = Twist()
        self.cmd_pub.publish(msg)

    def _generate_straight_path_points(
        self,
        start: CurrentPosition,
        target: TopologyTeachTarget,
        step: float,
    ) -> List[PathPoint]:
        """
        从当前 map->body 位姿到候选终点生成直线参考点。
        示教阶段不做全局规划，yaw 默认沿直线方向。
        """
        dx = float(target.x) - start.x
        dy = float(target.y) - start.y
        distance = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx) if distance > 1e-6 else start.yaw
        count = max(2, int(math.ceil(distance / max(step, 1e-3))) + 1)
        points: List[PathPoint] = []
        for index in range(count):
            ratio = index / (count - 1)
            points.append(
                PathPoint(
                    x=start.x + dx * ratio,
                    y=start.y + dy * ratio,
                    z=start.z,
                    yaw=yaw,
                )
            )
        return points

    def _publish_teach_session(self, session: TopologyTeachSession) -> None:
        """
        发布示教候选目标、直线参考路径和 JSON 状态。
        直线控制节点后续只需要订阅这些 topic。
        """
        goal = PoseStamped()
        goal.header.frame_id = "map"
        goal.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.position.x = session.target_pose.x
        goal.pose.position.y = session.target_pose.y
        goal.pose.position.z = session.target_pose.z
        path_yaw = session.path_points[-1].yaw if session.path_points else session.target_pose.yaw
        goal.pose.orientation = self._yaw_to_quat(path_yaw)
        self.teach_goal_pub.publish(goal)

        path = NavPath()
        path.header = goal.header
        for point in session.path_points:
            pose = PoseStamped()
            pose.header = goal.header
            pose.pose.position.x = point.x
            pose.pose.position.y = point.y
            pose.pose.position.z = point.z
            pose.pose.orientation = self._yaw_to_quat(point.yaw)
            path.poses.append(pose)
        self.teach_path_pub.publish(path)

        state_msg = String()
        state_msg.data = json.dumps(self._model_to_dict(session), ensure_ascii=False)
        self.teach_state_pub.publish(state_msg)

    def _publish_teach_state_text(self, status: str) -> None:
        """
        发布简单示教状态，主要用于取消/清空时通知下游节点。
        """
        state_msg = String()
        state_msg.data = json.dumps(
            {
                "status": status,
                "updated_at": datetime.now().isoformat(),
            },
            ensure_ascii=False,
        )
        self.teach_state_pub.publish(state_msg)

    def _normalize_map_name(self, map_name: Optional[str]) -> str:
        """
        校验并规整地图名。
        地图名只允许成为文件夹名，不允许路径穿越或 shell 特殊字符。
        """
        candidate = (map_name or "").strip()
        if not candidate:
            candidate = datetime.now().strftime("map_%Y%m%d_%H%M%S")
        if not _SAFE_MAP_NAME.fullmatch(candidate):
            raise ValueError("map_name can only contain letters, numbers, underscore, dash and dot")
        return candidate

    def _resolve_path(self, raw_path: str, base: Optional[Path] = None) -> Path:
        """
        把前端传来的路径规整为绝对路径。
        相对路径默认相对 unitree-b2-slam-web 项目根目录，而不是 FastAPI 启动目录。
        """
        path = Path(raw_path).expanduser()
        if path.is_absolute():
            return path.resolve()
        return ((base or self.project_root) / path).resolve()

    def _resolve_map_dir(
        self,
        map_name: Optional[str],
        save_root: Optional[str],
        save_dir: Optional[str],
    ) -> Tuple[str, Path]:
        """
        根据 save_dir 或 save_root/map_name 计算本次建图输出目录。
        save_dir 优先；未传 save_dir 时 map_name 就是生成的文件夹名。
        """
        if save_dir:
            resolved_dir = self._resolve_path(save_dir)
            resolved_name = self._normalize_map_name(map_name or resolved_dir.name)
            return resolved_name, resolved_dir

        resolved_name = self._normalize_map_name(map_name)
        root = self._resolve_path(save_root) if save_root else self.default_map_root.expanduser().resolve()
        return resolved_name, (root / resolved_name).resolve()

    def _global_map_path(self, map_dir: Path, global_map_name: str) -> Path:
        """
        拼出 PGO 保存后的全局 PCD 地图路径。
        """
        return (map_dir / global_map_name).resolve()

    def _resolve_catalog_or_path_map(
        self,
        map_name: Optional[str],
        save_root: Optional[str],
        save_dir: Optional[str],
        map_path: Optional[str],
    ) -> Path:
        """
        根据显式 map_path、地图名、地图目录或当前选择，得到 PCD 地图路径。
        """
        if map_path:
            path = self._resolve_path(map_path)
            return path if path.suffix == ".pcd" else path.with_suffix(".pcd")

        if map_name and not save_dir and not save_root:
            return self.map_catalog.resolve_pcd_path(map_name)

        if save_dir or map_name:
            _, map_dir = self._resolve_map_dir(map_name, save_root, save_dir)
            return self._global_map_path(map_dir, self.map_catalog.global_map_name)

        if self.selected_map_path is not None:
            return self.selected_map_path

        if self.last_map_path is not None:
            return self.last_map_path

        raise ValueError("select a map or provide map_path/map_name before starting localization or navigation")

    def _resolve_relocalization_map_path(self, config: RelocalizationConfig) -> Path:
        """
        根据 map_path、save_dir 或 save_root/map_name 计算重定位要加载的 PCD 文件。
        """
        return self._resolve_catalog_or_path_map(
            config.map_name,
            config.save_root,
            config.save_dir,
            config.map_path,
        )

    def _wait_for_service(self, client, service_name: str, timeout_sec: float) -> None:
        """
        等待真实 ROS service 可用；超时后抛错，不返回假成功。
        """
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=0.2):
                return
        raise TimeoutError(f"ROS service '{service_name}' is not available")

    def _call_service(self, client, request, service_name: str, timeout_sec: float = 8.0):
        """
        在后台 executor 已经 spin 的前提下，同步等待一次 service 响应。
        """
        self._wait_for_service(client, service_name, timeout_sec)
        future = client.call_async(request)
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if future.done():
                error = future.exception()
                if error is not None:
                    raise RuntimeError(f"ROS service '{service_name}' failed: {error}")
                return future.result()
            time.sleep(0.05)
        raise TimeoutError(f"ROS service '{service_name}' call timed out")

    def _active_ros_node_names(self) -> List[str]:
        """
        返回当前 ROS graph 中的完整节点名，例如 /localizer/localizer_node。
        """
        getter = getattr(self.node, "get_node_names_and_namespaces", None)
        if getter is None:
            names = getattr(self.node, "get_node_names", lambda: [])()
            return sorted({f"/{str(name).lstrip('/')}" for name in names})
        active = []
        for name, namespace in getter():
            clean_name = str(name).lstrip("/")
            clean_namespace = str(namespace or "/")
            if not clean_namespace.startswith("/"):
                clean_namespace = f"/{clean_namespace}"
            clean_namespace = clean_namespace.rstrip("/")
            if clean_namespace:
                active.append(f"{clean_namespace}/{clean_name}")
            else:
                active.append(f"/{clean_name}")
        return sorted(active)

    def _count_existing_ros_node(self, node_name: str) -> int:
        """
        统计指定完整节点名出现次数；重复节点名通常表示外部残留或多 launch 冲突。
        """
        return sum(1 for active_name in self._active_ros_node_names() if active_name == node_name)

    def _find_existing_ros_nodes(self, node_names: List[str]) -> List[str]:
        """
        查找指定完整节点名是否已经存在，避免 Web 重复启动同名 ROS 节点。
        """
        active = set(self._active_ros_node_names())
        return [name for name in node_names if name in active]

    def _wait_for_ros_nodes_absent(self, node_names: List[str], timeout_sec: float = 3.0) -> List[str]:
        """
        等待指定 ROS 节点从 graph 中消失，返回仍然存在的节点。
        """
        deadline = time.monotonic() + timeout_sec
        remaining = self._find_existing_ros_nodes(node_names)
        while remaining and time.monotonic() < deadline:
            time.sleep(0.1)
            remaining = self._find_existing_ros_nodes(node_names)
        return remaining

    def _format_existing_ros_nodes_notice(self, nodes: List[str], owner: str) -> str:
        """
        生成可直接返回给前端的重复节点提示。
        """
        node_text = ", ".join(nodes)
        return (
            f"Existing {owner} ROS node already running: {node_text}. "
            "Stop the stale launch first, then start from Web again."
        )

    def shutdown(self) -> None:
        """
        FastAPI 退出时清理 Web 拥有的 ROS launch，避免子进程被 systemd 接管后残留。
        """
        if getattr(self, "_shutdown_started", False):
            return
        self._shutdown_started = True

        goal_handle = getattr(self, "current_goal_handle", None)
        if goal_handle is not None:
            try:
                goal_handle.cancel_goal_async()
            except Exception:
                pass

        try:
            self._publish_zero_cmd()
        except Exception:
            pass

        for manager_name in ("relocalization_manager", "navigation_manager", "mapping_manager"):
            manager = getattr(self, manager_name, None)
            if manager is None:
                continue
            try:
                manager.stop()
            except Exception:
                pass

        self.current_goal_handle = None
        self.current_goal_node_name = None
        self.paused_goal_node_name = None
        try:
            self._clear_active_task_sequence()
        except Exception:
            pass
        self.teach_session = None
        self.state = SystemState.IDLE

        executor = getattr(self, "executor", None)
        if executor is not None:
            try:
                executor.shutdown()
            except Exception:
                pass

        spin_thread = getattr(self, "spin_thread", None)
        if spin_thread is not None:
            try:
                spin_thread.join(timeout=2.0)
            except Exception:
                pass

        node = getattr(self, "node", None)
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass

        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

    # ============================================================
    # 地图管理接口
    # ============================================================

    def get_map_catalog_config(self) -> dict:
        """
        返回 Web 地图管理默认配置。
        """
        return self.map_catalog.config_message()

    def list_maps(self) -> List[dict]:
        """
        扫描默认地图目录，返回可用于预览、导航和重定位的地图。
        """
        return self.map_catalog.list_maps()

    def get_map(self, map_name: str) -> dict:
        """
        查询单个地图文件夹。
        """
        return self.map_catalog.get_map(map_name)

    def select_map(self, seq: str, map_name: str) -> Feedback:
        """
        选择后续导航和重定位默认使用的地图。
        """
        try:
            info = self.map_catalog.get_map(map_name)
            self._load_topology_context(str(info["name"]))
        except Exception as e:
            return self._create_feedback(seq, False, f"Failed to select map: {str(e)}")
        self.selected_map_name = str(info["name"])
        self.selected_map_path = Path(str(info["pcd_path"]))
        self.last_map_name = self.selected_map_name
        self.last_map_dir = self.selected_map_path.parent
        self.last_map_path = self.selected_map_path
        return self._create_feedback(
            seq,
            True,
            f"Map selected for navigation, relocalization and topology: {self.selected_map_name}",
            {
                "map": info,
                "topology_path": str(self.topology_path) if self.topology_path else None,
                "node_count": len(self.nodes),
                "task_count": len(self.tasks),
            },
        )

    def delete_map(self, seq: str, map_name: str) -> Feedback:
        """
        删除默认地图根目录下的地图文件夹。
        """
        if self.mapping_manager.current_state() is not None:
            return self._create_feedback(seq, False, "Stop mapping before deleting maps.")
        if self.navigation_manager.current_state() is not None:
            return self._create_feedback(seq, False, "Stop navigation before deleting maps.")
        external_nodes = self._find_existing_ros_nodes(["/localizer/localizer_node", "/topo_nav_node"])
        if external_nodes:
            return self._create_feedback(
                seq,
                False,
                self._format_existing_ros_nodes_notice(external_nodes, "map-consuming"),
            )
        try:
            info = self.map_catalog.delete_map(map_name)
        except Exception as e:
            return self._create_feedback(seq, False, f"Failed to delete map: {str(e)}")
        if self.selected_map_name == info["name"]:
            self.selected_map_name = None
            self.selected_map_path = None
        if self.last_map_name == info["name"]:
            self.last_map_name = None
            self.last_map_dir = None
            self.last_map_path = None
        return self._create_feedback(seq, True, f"Map deleted: {info['name']}", {"map": info})

    def load_map_preview(self, map_name: str, max_points: int = 100000) -> dict:
        """
        加载地图 PCD 供前端 3D 预览。
        """
        info = self.map_catalog.get_map(map_name)
        return self.load_pcd_map(str(info["pcd_path"]), max_points=max_points)

    def _topology_file_for_map(self, map_name: str) -> Tuple[str, Path]:
        """
        获取某张地图对应的拓扑 JSON 路径。
        """
        info = self.map_catalog.get_map(map_name)
        return str(info["name"]), Path(str(info["dir"])) / "topology.json"

    def _read_topology_map_for_map(self, map_name: str) -> Tuple[TopologyMap, str, Path]:
        """
        只读取指定地图的 topology.json，不修改当前内存拓扑上下文。
        """
        safe_name, topology_path = self._topology_file_for_map(map_name)
        if not topology_path.exists():
            return TopologyMap(map_name=safe_name, nodes=[], edges=[], tasks=[]), safe_name, topology_path

        try:
            raw = json.loads(topology_path.read_text(encoding="utf-8"))
            topo_map = TopologyMap(**raw)
        except Exception as exc:
            raise ValueError(f"Failed to read topology file {topology_path}: {exc}") from exc

        if topo_map.map_name and topo_map.map_name != safe_name:
            topo_map = topo_map.copy(update={"map_name": safe_name})
        elif not topo_map.map_name:
            topo_map = topo_map.copy(update={"map_name": safe_name})
        return topo_map, safe_name, topology_path

    def _topology_snapshot(self) -> TopologyMap:
        """
        把当前内存拓扑整理成可保存的模型。
        """
        tasks = [
            task.copy(update={"map_name": task.map_name or self.topology_map_name})
            for task in self.tasks.values()
        ]
        return TopologyMap(
            map_name=self.topology_map_name,
            nodes=list(self.nodes.values()),
            edges=list(self.edges.values()),
            tasks=tasks,
            metadata={
                "updated_at": datetime.now().isoformat(),
                "node_count": len(self.nodes),
                "edge_count": len(self.edges),
                "task_count": len(self.tasks),
                "topology_path": str(self.topology_path) if self.topology_path else None,
            },
        )

    def _apply_topology_map(
        self,
        topo_map: TopologyMap,
        map_name: Optional[str],
        topology_path: Optional[Path],
    ) -> None:
        """
        将拓扑模型加载到当前内存上下文。
        """
        self.nodes.clear()
        self.edges.clear()
        self.tasks.clear()

        for node in topo_map.nodes:
            self.nodes[node.name] = node

        for edge in topo_map.edges:
            self.edges[edge.name] = edge

        for task in topo_map.tasks:
            bound_task = task.copy(update={"map_name": task.map_name or map_name})
            self.tasks[bound_task.id] = bound_task

        self.topology_map_name = map_name
        self.topology_path = topology_path
        self.last_waypoint = ""
        self.teach_session = None

    def _load_topology_context(self, map_name: str) -> TopologyMap:
        """
        从地图目录自动加载 topology.json；不存在时使用空拓扑。
        """
        safe_name, topology_path = self._topology_file_for_map(map_name)
        if not topology_path.exists():
            topo_map = TopologyMap(map_name=safe_name, nodes=[], edges=[], tasks=[])
            self._apply_topology_map(topo_map, safe_name, topology_path)
            return topo_map

        topo_map, safe_name, topology_path = self._read_topology_map_for_map(map_name)
        self._apply_topology_map(topo_map, safe_name, topology_path)
        return topo_map

    def _ensure_topology_context(self, map_name: Optional[str] = None) -> None:
        """
        确保当前拓扑上下文已经绑定到某张地图。
        """
        requested = map_name or self.topology_map_name or self.selected_map_name
        if not requested:
            raise ValueError("Select a PCD map before editing topology.")
        if self.topology_map_name != requested or self.topology_path is None:
            self._load_topology_context(requested)

    def _save_current_topology(self) -> Path:
        """
        将当前拓扑自动保存到当前地图目录的 topology.json。
        """
        self._ensure_topology_context()
        if self.topology_path is None:
            raise ValueError("Topology path is not available.")
        topo_map = self._topology_snapshot()
        self.topology_path.write_text(
            json.dumps(self._model_to_dict(topo_map), ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        return self.topology_path

    # ============================================================
    # 建图接口
    # ============================================================

    def start_mapping(self, seq: str, config: Optional[MappingConfig] = None) -> Feedback:
        """
        Web 点击“开始建图”时调用。

        后端启动 pgo_g1.launch.py，并让该 launch 根据参数决定是否启动 FAST-LIO 和 RViz。
        """
        config = config or MappingConfig()
        if self.relocalization_manager.current_state() is not None:
            return self._create_feedback(seq, False, "Stop relocalization before starting mapping.")
        if self.navigation_manager.current_state() is not None:
            return self._create_feedback(seq, False, "Stop navigation before starting mapping.")
        external_nodes = self._find_existing_ros_nodes(["/localizer/localizer_node", "/topo_nav_node"])
        if external_nodes:
            return self._create_feedback(
                seq,
                False,
                self._format_existing_ros_nodes_notice(external_nodes, "localization/navigation"),
            )
        try:
            map_name, save_dir = self._resolve_map_dir(config.map_name, config.save_root, config.save_dir)
            save_dir.mkdir(parents=True, exist_ok=True)
        except Exception as e:
            self.state = SystemState.ERROR
            return self._create_feedback(seq, False, f"Invalid mapping save target: {str(e)}")

        launch_config = MappingLaunchConfig(
            pcdmap_index=config.pcdmap_index,
            map_name=map_name,
            save_dir=str(save_dir),
            save_patches=config.save_patches,
            use_lio=config.use_lio,
            rviz=config.rviz,
            robot_profile=config.robot_profile,
            lio_config_file=config.lio_config_file,
            pgo_config_file=config.pgo_config_file,
        )
        try:
            state = self.mapping_manager.start(launch_config)
        except Exception as e:
            self.state = SystemState.ERROR
            return self._create_feedback(seq, False, f"Failed to start mapping launch: {str(e)}")

        self.state = SystemState.MAPPING
        viz = state.viz
        map_path = self._global_map_path(save_dir, state.global_map_name)
        self.last_map_name = map_name
        self.last_map_dir = save_dir
        self.last_map_path = map_path
        details = {
            "pid": state.pid,
            "log_path": state.log_path,
            "map_name": map_name,
            "save_dir": str(save_dir),
            "map_path": str(map_path),
            "save_patches": config.save_patches,
            "global_map_name": state.global_map_name,
            "frontend_visualization": config.frontend_visualization,
            "rviz": state.config.rviz,
            "use_lio": state.config.use_lio,
            "lio_config_file": state.config.lio_config_file,
            "pgo_config_file": state.config.pgo_config_file,
            "viz_downsample": viz,
            "viz_topics": ["/fastlio2/viz_body_cloud", "/fastlio2/viz_world_cloud", "/fastlio2/lio_path"],
        }
        notice = (
            f"Mapping launch started, pid={state.pid}, map='{map_name}', save_dir='{save_dir}', "
            f"frontend_visualization={config.frontend_visualization}, rviz={state.config.rviz}. "
            f"Viz downsample: period={viz['visual_publish_period']}s, "
            f"resolution={viz['visual_cloud_resolution']}m. Log: {state.log_path}"
        )
        return self._create_feedback(
            seq,
            True,
            notice,
            details,
        )

    def stop_mapping(self, seq: str) -> Feedback:
        """
        Web 点击“停止建图”时调用。
        先调用 /pgo/save_maps 保存到本次建图目录，再关闭建图 launch 进程组。
        """
        state = self.mapping_manager.current_state()
        save_success = True
        save_message = "No mapping launch is running."
        save_dir = None
        map_path = None
        if state is not None:
            save_dir = Path(state.config.save_dir)
            map_path = self._global_map_path(save_dir, state.global_map_name)
            try:
                save_dir.mkdir(parents=True, exist_ok=True)
                request = SaveMaps.Request()
                request.file_path = str(save_dir)
                request.save_patches = state.config.save_patches
                response = self._call_service(self.save_maps_client, request, "/pgo/save_maps", timeout_sec=12.0)
                save_success = bool(response.success)
                save_message = str(response.message)
            except Exception as e:
                save_success = False
                save_message = str(e)

        result = self.mapping_manager.stop()
        self.state = SystemState.IDLE if save_success else SystemState.ERROR
        if not result.was_running:
            return self._create_feedback(seq, True, "No mapping launch is running.")
        details = {
            "pid": result.pid,
            "log_path": result.log_path,
            "save_success": save_success,
            "save_message": save_message,
            "save_dir": str(save_dir) if save_dir else None,
            "map_path": str(map_path) if map_path else None,
        }
        if save_success and map_path is not None:
            self.last_map_path = map_path
            self.last_map_dir = save_dir
            self.last_map_name = state.config.map_name
        return self._create_feedback(
            seq,
            save_success,
            f"Mapping launch stopped, pid={result.pid}. Save: {save_message}. Log: {result.log_path}",
            details,
        )

    # ============================================================
    # 重定位接口
    # ============================================================

    def start_relocalization(self, seq: str, config: Optional[RelocalizationConfig] = None) -> Feedback:
        """
        Web 点击“开始重定位”时调用。
        后端启动 localizer_launch.py，并加载真实 PCD 地图。
        """
        config = config or RelocalizationConfig()
        if self.mapping_manager.current_state() is not None:
            return self._create_feedback(seq, False, "Stop mapping before starting relocalization.")
        if self.navigation_manager.current_state() is not None:
            return self._create_feedback(seq, False, "Navigation already owns localizer. Use navigation relocalization instead.")
        if self.relocalization_manager.current_state() is not None:
            return self._create_feedback(seq, False, "Relocalization launch is already running.")
        existing_nodes = self._find_existing_ros_nodes(["/localizer/localizer_node"])
        if existing_nodes:
            return self._create_feedback(
                seq,
                False,
                self._format_existing_ros_nodes_notice(existing_nodes, "localizer"),
            )
        try:
            map_path = self._resolve_relocalization_map_path(config)
            if not map_path.exists():
                return self._create_feedback(seq, False, f"Relocalization map not found: {map_path}")
            launch_config = RelocalizationLaunchConfig(
                map_path=str(map_path),
                use_localizer_rviz=config.use_localizer_rviz,
                use_sim_time=config.use_sim_time,
                robot_profile=config.robot_profile,
            )
            state = self.relocalization_manager.start(launch_config)
        except Exception as e:
            self.state = SystemState.ERROR
            return self._create_feedback(seq, False, f"Failed to start relocalization launch: {str(e)}")

        self.last_map_path = map_path
        self.last_map_dir = map_path.parent
        self.last_map_name = config.map_name or map_path.parent.name
        self.state = SystemState.RELOCATION_OPEN
        return self._create_feedback(
            seq,
            True,
            f"Relocalization launch started, pid={state.pid}, map='{map_path}'. Log: {state.log_path}",
            {
                "pid": state.pid,
                "log_path": state.log_path,
                "map_path": str(map_path),
                "use_localizer_rviz": state.config.use_localizer_rviz,
                "robot_profile": state.config.robot_profile,
            },
        )

    def init_relocalization(
        self,
        seq: str,
        config: RelocalizationConfig,
    ) -> Feedback:
        """
        Web 输入初始位姿时调用。
        调用 /localizer/relocalize，把 PCD 地图和初始位姿传给 localizer。
        """
        if config.x is None or config.y is None or config.yaw is None:
            return self._create_feedback(seq, False, "x, y and yaw are required for relocalization init.")
        try:
            map_path = self._resolve_relocalization_map_path(config)
            if not map_path.exists():
                return self._create_feedback(seq, False, f"Relocalization map not found: {map_path}")
            request = Relocalize.Request()
            request.pcd_path = str(map_path)
            request.x = float(config.x)
            request.y = float(config.y)
            request.z = float(config.z) if config.z is not None else 0.0
            request.use_z = config.z is not None
            request.use_roll_pitch = False
            request.yaw = float(config.yaw)
            request.pitch = 0.0
            request.roll = 0.0
            response = self._call_service(self.relocalize_client, request, "/localizer/relocalize", timeout_sec=20.0)
        except Exception as e:
            self.state = SystemState.ERROR
            return self._create_feedback(seq, False, f"Relocalization service failed: {str(e)}")

        self.last_map_path = map_path
        self.last_map_dir = map_path.parent
        self.last_map_name = config.map_name or map_path.parent.name
        self.state = SystemState.RELOCATION_OPEN
        notice_prefix = (
            "Relocalization request sent"
            if bool(response.success)
            else "Relocalization request rejected"
        )
        return self._create_feedback(
            seq,
            bool(response.success),
            f"{notice_prefix}: {response.message}",
            {
                "map_path": str(map_path),
                "x": config.x,
                "y": config.y,
                "z": config.z,
                "yaw": config.yaw,
                "initial_pose_mode": "map_xyz" if config.z is not None else "map_2d_live_z",
            },
        )

    def check_relocalization(self, seq: str) -> Feedback:
        """
        查询 localizer 是否已经完成 ICP 重定位锁定。
        """
        try:
            request = IsValid.Request()
            request.code = 0
            response = self._call_service(self.relocalize_check_client, request, "/localizer/relocalize_check", timeout_sec=15.0)
        except TimeoutError as e:
            # 大图 ICP 对齐耗时较长时，检查服务不应误报失败。
            # 服务不可用（节点未启动）是真正的错误；其余超时只是“仍在配准中”，让前端继续轮询。
            if "not available" in str(e):
                return self._create_feedback(seq, False, f"Relocalization check failed: {str(e)}")
            self.state = SystemState.RELOCATION_OPEN
            return self._create_feedback(
                seq,
                False,
                "Relocalization is still aligning; wait and check again.",
                {"valid": False, "busy": True},
                record=False,
            )
        except Exception as e:
            return self._create_feedback(seq, False, f"Relocalization check failed: {str(e)}")

        self.state = SystemState.LOCALIZATION_COMPLETE if response.valid else SystemState.RELOCATION_OPEN
        if not response.valid:
            return self._create_feedback(
                seq,
                False,
                "Relocalization is still aligning.",
                {"valid": False},
                record=False,
            )
        return self._create_feedback(
            seq,
            True,
            "Relocalization locked.",
            {"valid": True},
        )

    def stop_relocalization(self, seq: str) -> Feedback:
        """
        关闭 Web 启动的 localizer_launch.py。
        """
        result = self.relocalization_manager.stop()
        self.state = SystemState.IDLE
        if not result.was_running:
            return self._create_feedback(seq, True, "No relocalization launch is running.")
        return self._create_feedback(
            seq,
            True,
            f"Relocalization launch stopped, pid={result.pid}. Log: {result.log_path}",
            {"pid": result.pid, "log_path": result.log_path},
        )

    # ============================================================
    # 拓扑节点和边
    # ============================================================

    def add_node(self, seq: str, node: Node, map_name: Optional[str] = None) -> Feedback:
        """
        添加一个航点。
        这个航点默认理解为 map 坐标系下的点。
        """
        try:
            self._ensure_topology_context(map_name)
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        if node.name in self.nodes:
            return self._create_feedback(seq, False, f"Node '{node.name}' already exists")

        spacing = validate_min_waypoint_distance(
            self.nodes.values(),
            x=node.x,
            y=node.y,
            z=node.z,
            min_distance=MIN_WAYPOINT_DISTANCE_M,
        )
        if not spacing.valid:
            return self._create_feedback(
                seq,
                False,
                (
                    f"Waypoint is too close to node '{spacing.nearest_node}': "
                    f"{spacing.distance:.2f}m < {spacing.min_distance:.2f}m"
                ),
                {
                    "nearest_node": spacing.nearest_node,
                    "distance": spacing.distance,
                    "min_distance": spacing.min_distance,
                },
            )

        self.nodes[node.name] = node
        try:
            save_path = self._save_current_topology()
        except Exception as e:
            return self._create_feedback(seq, False, f"Node added in memory, but topology save failed: {str(e)}")
        return self._create_feedback(
            seq,
            True,
            f"Node '{node.name}' added at map ({node.x:.2f}, {node.y:.2f}, yaw={node.yaw:.2f})",
            {"map_name": self.topology_map_name, "topology_path": str(save_path)},
        )

    def add_edge(self, seq: str, edge: Edge, map_name: Optional[str] = None) -> Feedback:
        """
        添加一条边。
        边代表 start_node -> end_node 的路线段。
        avoid_method 可以用于后续 stop / avoid / replan。
        """
        try:
            self._ensure_topology_context(map_name)
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        if edge.start_node not in self.nodes:
            return self._create_feedback(seq, False, f"Start node '{edge.start_node}' not found")

        if edge.end_node not in self.nodes:
            return self._create_feedback(seq, False, f"End node '{edge.end_node}' not found")

        if edge.name in self.edges:
            return self._create_feedback(seq, False, f"Edge '{edge.name}' already exists")

        if edge.weight is None:
            edge = edge.copy(update={"weight": edge.length})
        self.edges[edge.name] = edge
        try:
            save_path = self._save_current_topology()
        except Exception as e:
            return self._create_feedback(seq, False, f"Edge added in memory, but topology save failed: {str(e)}")
        return self._create_feedback(
            seq,
            True,
            f"Edge '{edge.name}' added: {edge.start_node} -> {edge.end_node}, avoid_method={edge.avoid_method}",
            {"map_name": self.topology_map_name, "topology_path": str(save_path)},
        )

    def delete_item(self, seq: str, name: str, map_name: Optional[str] = None) -> Feedback:
        """
        删除节点或边。
        """
        try:
            self._ensure_topology_context(map_name)
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        if name in self.nodes:
            del self.nodes[name]

            # 顺便删除和这个节点相关的边。
            related_edges = [
                edge_name
                for edge_name, edge in self.edges.items()
                if edge.start_node == name or edge.end_node == name
            ]
            for edge_name in related_edges:
                del self.edges[edge_name]

            try:
                save_path = self._save_current_topology()
            except Exception as e:
                return self._create_feedback(seq, False, f"Node deleted in memory, but topology save failed: {str(e)}")
            return self._create_feedback(
                seq,
                True,
                f"Node '{name}' deleted, {len(related_edges)} related edges removed",
                {"map_name": self.topology_map_name, "topology_path": str(save_path)},
            )

        if name in self.edges:
            del self.edges[name]
            try:
                save_path = self._save_current_topology()
            except Exception as e:
                return self._create_feedback(seq, False, f"Edge deleted in memory, but topology save failed: {str(e)}")
            return self._create_feedback(
                seq,
                True,
                f"Edge '{name}' deleted",
                {"map_name": self.topology_map_name, "topology_path": str(save_path)},
            )

        return self._create_feedback(seq, False, f"Item '{name}' not found")

    def query_item(self, seq: str, name: str):
        """
        查询节点或边。
        这个接口 main.py 直接返回 dict，所以这里也返回 dict。
        """
        if name in self.nodes:
            return {
                "feedback": self._create_feedback(seq, True, f"Node '{name}' found"),
                "type": "node",
                "data": self.nodes[name],
            }

        if name in self.edges:
            return {
                "feedback": self._create_feedback(seq, True, f"Edge '{name}' found"),
                "type": "edge",
                "data": self.edges[name],
            }

        return {
            "feedback": self._create_feedback(seq, False, f"Item '{name}' not found"),
            "type": None,
            "data": None,
        }

    def get_all_nodes(self) -> List[Node]:
        """
        返回所有航点。
        """
        return list(self.nodes.values())

    def get_all_edges(self) -> List[Edge]:
        """
        返回所有边。
        """
        return list(self.edges.values())

    # ============================================================
    # 当前位姿：查询 TF reference frame -> body
    # ============================================================

    def _get_body_position(self, reference_frame: str) -> CurrentPosition:
        try:
            tf = self.tf_buffer.lookup_transform(
                reference_frame,
                "body",
                rclpy.time.Time(),
                timeout=Duration(seconds=0.2),
            )

            x = tf.transform.translation.x
            y = tf.transform.translation.y
            z = tf.transform.translation.z

            q = tf.transform.rotation
            roll, pitch, yaw = self._quat_to_rpy(q.x, q.y, q.z, q.w)

            return CurrentPosition(
                x=x,
                y=y,
                z=z,
                roll=roll,
                pitch=pitch,
                yaw=yaw,
                timestamp=datetime.now().isoformat(),
            )

        except Exception as e:
            raise RuntimeError(
                f"Failed to lookup TF {reference_frame}->body: {str(e)}")

    def get_current_position(self) -> CurrentPosition:
        """查询机器人当前在 map 坐标系下的位置。"""
        return self._get_body_position("map")

    def get_current_odom_position(self) -> CurrentPosition:
        """查询不受 localizer 地图校正影响的 odom -> body 位姿。"""
        return self._get_body_position("odom")

    def get_odom_message(self, navigation_visual_session_id: Optional[int] = None) -> dict:
        """
        返回前端实时可视化使用的 FAST-LIO 里程计。
        """
        return self.frontend_viz.get_odom_message(navigation_visual_session_id)

    def get_trajectory_message(self, navigation_visual_session_id: Optional[int] = None) -> dict:
        """
        返回前端实时可视化使用的 FAST-LIO 轨迹。
        """
        return self.frontend_viz.get_trajectory_message(navigation_visual_session_id)

    def get_viz_cloud_message(self, navigation_visual_session_id: Optional[int] = None) -> dict:
        """
        返回前端实时可视化使用的 FAST-LIO 降采样点云。
        """
        return self.frontend_viz.get_viz_cloud_message(navigation_visual_session_id)

    def load_pcd_map(self, pcd_path: str, max_points: int = 50000) -> dict:
        """
        加载已保存的 PCD 地图文件，返回前端可渲染的点云数据。
        """
        return self.frontend_viz.load_pcd_map(pcd_path, max_points=max_points)

    def record_waypoint(
        self,
        seq: str,
        name: str,
        connect_from: Optional[str] = None,
        map_name: Optional[str] = None,
    ) -> Feedback:
        """
        一键记录当前位置为航点。

        网页点击“记录当前位置”后：
        1. 后端查 TF map -> body
        2. 把当前位姿保存成 Node
        """
        name = name.strip()
        if not name:
            return self._create_feedback(seq, False, "Waypoint name cannot be empty")

        try:
            self._ensure_topology_context(map_name)
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        if name in self.nodes:
            return self._create_feedback(seq, False, f"Waypoint '{name}' already exists")

        safety = getattr(self, "navigation_safety", None)
        if safety is not None:
            if safety.get("state") not in (None, "NORMAL"):
                return self._create_feedback(
                    seq,
                    False,
                    (
                        "Waypoint localization verification failed: safety state="
                        f"{safety.get('state')} fault={safety.get('fault_code') or ''}"
                    ),
                    {"safety": safety},
                )
            evidence = safety.get("evidence") or {}
            if evidence.get("Q") not in (None, "HEALTHY"):
                return self._create_feedback(
                    seq,
                    False,
                    f"Waypoint localization verification failed: Q={evidence.get('Q')}",
                    {"safety": safety},
                )
            if evidence.get("C") not in (None, "HEALTHY"):
                return self._create_feedback(
                    seq,
                    False,
                    f"Waypoint localization verification failed: C={evidence.get('C')}",
                    {"safety": safety},
                )

        explicit_connect_from = connect_from.strip() if connect_from else None
        if explicit_connect_from and explicit_connect_from not in self.nodes:
            return self._create_feedback(seq, False, f"Connect-from node '{explicit_connect_from}' not found")

        try:
            pos = self.get_current_position()
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        node = Node(
            name=name,
            x=pos.x,
            y=pos.y,
            z=pos.z,
            roll=pos.roll,
            pitch=pos.pitch,
            yaw=pos.yaw,
        )

        spacing = validate_min_waypoint_distance(
            self.nodes.values(),
            x=node.x,
            y=node.y,
            z=node.z,
            min_distance=MIN_WAYPOINT_DISTANCE_M,
        )
        if not spacing.valid:
            return self._create_feedback(
                seq,
                False,
                (
                    f"Waypoint is too close to node '{spacing.nearest_node}': "
                    f"{spacing.distance:.2f}m < {spacing.min_distance:.2f}m"
                ),
                {
                    "nearest_node": spacing.nearest_node,
                    "distance": spacing.distance,
                    "min_distance": spacing.min_distance,
                },
            )

        self.nodes[name] = node

        notice = f"Waypoint '{name}' recorded at map ({node.x:.2f}, {node.y:.2f}, yaw={node.yaw:.2f})"

        # 如果前端显式指定起点，优先按该起点连边；否则沿用最近记录点。
        edge_start_name = explicit_connect_from or self.last_waypoint
        if edge_start_name and edge_start_name in self.nodes and edge_start_name != node.name:
            last = self.nodes[edge_start_name]
            length = math.sqrt(
                (node.x - last.x) ** 2
                + (node.y - last.y) ** 2
                + (node.z - last.z) ** 2
            )

            edge_name = f"{edge_start_name}_to_{name}"
            suffix = 2
            while edge_name in self.edges:
                edge_name = f"{edge_start_name}_to_{name}_{suffix}"
                suffix += 1
            self.edges[edge_name] = Edge(
                name=edge_name,
                start_node=edge_start_name,
                end_node=name,
                length=length,
                weight=length,
                speed=0.3,
                avoid_method=0,
                obstacle_policy="stop_wait",
                bidirectional=True,
            )

            notice += f", edge '{edge_name}' created, length={length:.2f}m"

        self.last_waypoint = name
        try:
            save_path = self._save_current_topology()
        except Exception as e:
            return self._create_feedback(seq, False, f"Waypoint recorded in memory, but topology save failed: {str(e)}")
        return self._create_feedback(
            seq,
            True,
            notice,
            {"map_name": self.topology_map_name, "topology_path": str(save_path)},
        )

    def start_topology_teach(self, seq: str, target: TopologyTeachTarget) -> Feedback:
        """
        发送拓扑示教候选终点。

        示教模式只验证“当前位姿 -> 候选终点”的直线段：
        - 后端生成直线 Path 并发布给后续控制节点
        - 控制节点应遇障停车，不做绕障
        - 正式拓扑点必须在 confirm 阶段由当前 map->body 位姿生成
        """
        try:
            self._ensure_topology_context()
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        node_name = target.node_name.strip()
        if not node_name:
            return self._create_feedback(seq, False, "Candidate node name cannot be empty")
        if node_name in self.nodes:
            return self._create_feedback(seq, False, f"Node '{node_name}' already exists")

        connect_from = target.connect_from.strip() if target.connect_from else None
        if connect_from and connect_from not in self.nodes:
            return self._create_feedback(seq, False, f"Connect-from node '{connect_from}' not found")

        if self.state not in (SystemState.LOCALIZATION_COMPLETE, SystemState.NAVIGATION):
            return self._create_feedback(
                seq,
                False,
                "Finish relocalization lock and confirm map->body pose before topology teaching.",
            )

        try:
            start_pose = self.get_current_position()
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        path_points = self._generate_straight_path_points(start_pose, target, target.path_step)
        path_yaw = path_points[-1].yaw if path_points else start_pose.yaw
        target_pose = Node(
            name=node_name,
            x=float(target.x),
            y=float(target.y),
            z=start_pose.z,
            yaw=path_yaw,
        )
        session = TopologyTeachSession(
            id=seq,
            map_name=self.topology_map_name,
            status="target_sent",
            target_node_name=node_name,
            connect_from=connect_from,
            start_pose=start_pose,
            target_pose=target_pose,
            path_points=path_points,
            obstacle_policy="stop",
            updated_at=datetime.now().isoformat(),
        )
        self.teach_session = session
        try:
            self._publish_teach_session(session)
        except Exception as e:
            return self._create_feedback(seq, False, f"Teach session created, but ROS publish failed: {str(e)}")

        distance = math.hypot(target_pose.x - start_pose.x, target_pose.y - start_pose.y)
        return self._create_feedback(
            seq,
            True,
            f"Teach target published: '{node_name}', straight distance={distance:.2f}m, obstacle_policy=stop",
            {
                "session": self._model_to_dict(session),
                "teach_topics": {
                    "goal": "/slam_web/topology_teach/goal",
                    "path": "/slam_web/topology_teach/path",
                    "state": "/slam_web/topology_teach/state",
                },
            },
        )

    def get_topology_teach_status(self) -> Optional[TopologyTeachSession]:
        """
        返回当前示教会话。
        """
        return self.teach_session

    def confirm_topology_teach(self, seq: str, confirm: TopologyTeachConfirm) -> Feedback:
        """
        到达候选终点后，使用当前 map->body 位姿保存正式拓扑点。
        """
        session = self.teach_session
        if session is None:
            return self._create_feedback(seq, False, "No active topology teach session")

        try:
            self._ensure_topology_context(session.map_name)
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        node_name = (confirm.node_name or session.target_node_name).strip()
        if not node_name:
            return self._create_feedback(seq, False, "Node name cannot be empty")
        if node_name in self.nodes:
            return self._create_feedback(seq, False, f"Node '{node_name}' already exists")

        try:
            current = self.get_current_position()
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        target_distance = math.hypot(current.x - session.target_pose.x, current.y - session.target_pose.y)
        if target_distance > confirm.target_tolerance:
            return self._create_feedback(
                seq,
                False,
                (
                    f"Current pose is {target_distance:.2f}m away from teach target; "
                    f"must be within {confirm.target_tolerance:.2f}m before recording."
                ),
                {
                    "target_distance": target_distance,
                    "target_tolerance": confirm.target_tolerance,
                    "session": self._model_to_dict(session),
                },
            )

        node = Node(
            name=node_name,
            x=current.x,
            y=current.y,
            z=current.z,
            roll=current.roll,
            pitch=current.pitch,
            yaw=current.yaw,
        )
        spacing = validate_min_waypoint_distance(
            self.nodes.values(),
            x=node.x,
            y=node.y,
            z=node.z,
            min_distance=MIN_WAYPOINT_DISTANCE_M,
        )
        if not spacing.valid:
            return self._create_feedback(
                seq,
                False,
                (
                    f"Teach node is too close to node '{spacing.nearest_node}': "
                    f"{spacing.distance:.2f}m < {spacing.min_distance:.2f}m"
                ),
                {
                    "nearest_node": spacing.nearest_node,
                    "distance": spacing.distance,
                    "min_distance": spacing.min_distance,
                },
            )
        self.nodes[node.name] = node

        edge_details = None
        connect_from = confirm.connect_from or session.connect_from
        if confirm.create_edge and connect_from:
            if connect_from not in self.nodes:
                del self.nodes[node.name]
                return self._create_feedback(seq, False, f"Connect-from node '{connect_from}' not found")
            if connect_from == node.name:
                del self.nodes[node.name]
                return self._create_feedback(seq, False, "Cannot create an edge from a node to itself")

            start = self.nodes[connect_from]
            length = math.sqrt(
                (node.x - start.x) ** 2
                + (node.y - start.y) ** 2
                + (node.z - start.z) ** 2
            )
            edge_name = f"{connect_from}_to_{node.name}"
            suffix = 2
            while edge_name in self.edges:
                edge_name = f"{connect_from}_to_{node.name}_{suffix}"
                suffix += 1
            edge = Edge(
                name=edge_name,
                start_node=connect_from,
                end_node=node.name,
                length=length,
                weight=length,
                speed=confirm.edge_speed,
                avoid_method=confirm.edge_avoid_method,
                obstacle_policy="stop_wait",
                bidirectional=True,
            )
            self.edges[edge.name] = edge
            edge_details = self._model_to_dict(edge)

        self.last_waypoint = node.name
        self.teach_session = session.copy(
            update={
                "status": "confirmed",
                "target_node_name": node.name,
                "updated_at": datetime.now().isoformat(),
            }
        )

        try:
            save_path = self._save_current_topology()
            self._publish_teach_session(self.teach_session)
        except Exception as e:
            return self._create_feedback(seq, False, f"Teach node recorded in memory, but save/publish failed: {str(e)}")

        return self._create_feedback(
            seq,
            True,
            f"Teach node '{node.name}' recorded from current map->body pose",
            {
                "map_name": self.topology_map_name,
                "topology_path": str(save_path),
                "node": self._model_to_dict(node),
                "edge": edge_details,
                "target_distance": target_distance,
            },
        )

    def cancel_topology_teach(self, seq: str) -> Feedback:
        """
        取消当前示教会话并发布零速度。
        """
        had_session = self.teach_session is not None
        self.teach_session = None
        self._publish_zero_cmd()
        try:
            self._publish_teach_state_text("cancelled")
        except Exception:
            pass
        return self._create_feedback(
            seq,
            True,
            "Topology teach session cancelled; zero /cmd_vel published.",
            {"had_session": had_session},
        )

    # ============================================================
    # 导航接口
    # ============================================================

    def _resolve_navigation_map_path(self, config: Optional[NavigationConfig]) -> Path:
        """
        根据导航启动配置或当前选择，得到导航要使用的 PCD 地图路径。
        """
        config = config or NavigationConfig()
        return self._resolve_catalog_or_path_map(
            config.map_name,
            config.save_root,
            config.save_dir,
            config.map_path,
        )

    def start_navigation(self, seq: str, config: Optional[NavigationConfig] = None) -> Feedback:
        """
        Web 点击“开始导航”时调用。
        后端通过 unitree_navigation_bringup 启动 localizer/topo nav。
        """
        config = config or NavigationConfig()
        if self.mapping_manager.current_state() is not None:
            return self._create_feedback(seq, False, "Stop mapping before starting navigation.")
        if self.navigation_manager.current_state() is not None:
            return self._create_feedback(seq, False, "Navigation launch is already running.")
        localizer_state = None
        standalone_reloc = None
        start_localizer = config.localizer_mode == "managed"
        if start_localizer:
            owned_relocalization_running = self.relocalization_manager.current_state() is not None
            localizer_node_count = self._count_existing_ros_node("/localizer/localizer_node")
            if not owned_relocalization_running and localizer_node_count > 0:
                return self._create_feedback(
                    seq,
                    False,
                    self._format_existing_ros_nodes_notice(["/localizer/localizer_node"], "localizer"),
                )
            if owned_relocalization_running and localizer_node_count > 1:
                return self._create_feedback(
                    seq,
                    False,
                    self._format_existing_ros_nodes_notice(["/localizer/localizer_node"], "duplicate localizer"),
                )
            if owned_relocalization_running:
                standalone_reloc = self.relocalization_manager.stop()
                lingering_localizer_nodes = self._wait_for_ros_nodes_absent(["/localizer/localizer_node"], timeout_sec=3.0)
                if lingering_localizer_nodes:
                    return self._create_feedback(
                        seq,
                        False,
                        self._format_existing_ros_nodes_notice(lingering_localizer_nodes, "stale localizer"),
                    )
        else:
            if self.relocalization_manager.current_state() is not None:
                return self._create_feedback(
                    seq,
                    False,
                    "External localizer mode cannot attach while Web owns a relocalization launch. Stop it first or use managed mode.",
                )
            localizer_node_count = self._count_existing_ros_node("/localizer/localizer_node")
            if localizer_node_count != 1:
                return self._create_feedback(
                    seq,
                    False,
                    "External localizer mode requires exactly one /localizer/localizer_node; "
                    f"found {localizer_node_count}. Start the terminal/RViz launch once, then retry.",
                )
        existing_nav_nodes = self._find_existing_ros_nodes(["/topo_nav_node"])
        if existing_nav_nodes:
            return self._create_feedback(
                seq,
                False,
                self._format_existing_ros_nodes_notice(existing_nav_nodes, "topological navigation"),
            )
        try:
            map_path = self._resolve_navigation_map_path(config)
            if not map_path.exists():
                return self._create_feedback(seq, False, f"Navigation map PCD not found: {map_path}")
            topology_path = Path(config.topology_file).expanduser().resolve() if config.topology_file else map_path.parent / "topology.json"
            topology_path.parent.mkdir(parents=True, exist_ok=True)
            map_name = config.map_name or map_path.parent.name
            if not config.topology_file:
                self._load_topology_context(map_name)

            launch_config = NavigationLaunchConfig(
                map_path=str(map_path),
                launch_file=self._topo_nav_launch_file_for_profile(config.robot_profile),
                map_basename=self.map_catalog.map_basename,
                start_localizer=start_localizer,
                start_g1_bridge=config.start_g1_bridge,
                start_scan_clear=config.start_scan_clear,
                nav2_autostart=config.nav2_autostart,
                use_rviz=config.use_rviz,
                use_sim_time=config.use_sim_time,
                nav2_params_file=config.nav2_params_file,
                topo_nav_params_file=config.topo_nav_params_file,
                topology_file=str(topology_path),
            )
            state = self.navigation_manager.start(launch_config)
        except Exception as e:
            if localizer_state is not None:
                self.relocalization_manager.stop()
            self.state = SystemState.ERROR
            return self._create_feedback(seq, False, f"Failed to start navigation launch: {str(e)}")
        self.selected_map_name = map_path.parent.name
        self.selected_map_path = map_path
        self.last_map_name = self.selected_map_name
        self.last_map_dir = map_path.parent
        self.last_map_path = map_path
        self.active_navigation_map_name = self.selected_map_name
        self.active_navigation_topology_path = topology_path
        self.active_localizer_mode = config.localizer_mode
        self.bridge_motion_enabled = True if state.config.start_g1_bridge else None
        self._set_navigation_status(
            active=False,
            state="launch_started",
            goal_node=None,
            current_node=None,
            target_node=None,
            distance_remaining=None,
            obstacle_wait_count=0,
            message="Topological navigation launch started; waiting for relocalization lock.",
            planned_nodes=[],
        )
        self.state = SystemState.NAVIGATION_NODE_OPEN
        return self._create_feedback(
            seq,
            True,
            f"Topological navigation launch started, pid={state.pid}, map='{map_path}'. Run relocalization init before sending goals.",
            {
                "pid": state.pid,
                "log_path": state.log_path,
                "map_name": self.selected_map_name,
                "map_path": str(map_path),
                "topology_path": str(topology_path),
                "standalone_relocalization_stopped": standalone_reloc.was_running if standalone_reloc else False,
                "localizer_pid": localizer_state.pid if localizer_state else None,
                "localizer_log_path": localizer_state.log_path if localizer_state else None,
                "localizer_mode": config.localizer_mode,
                "navigation_backend": "unitree_navigation_bringup",
                "robot_profile": config.robot_profile,
                "start_localizer": state.config.start_localizer,
                "start_g1_bridge": state.config.start_g1_bridge,
                "use_sim_time": state.config.use_sim_time,
            },
        )

    def _topo_nav_launch_file_for_profile(self, robot_profile: str) -> str:
        profile = (robot_profile or "g1").strip()
        if not _SAFE_MAP_NAME.fullmatch(profile):
            raise ValueError(f"Invalid robot_profile: {robot_profile}")
        return f"navigation_{profile}.launch.py"

    def list_navigation_profiles(self) -> list:
        """返回 profiles 目录下所有可用 profile 名列表。"""
        from pathlib import Path
        profiles_dir = Path(__file__).resolve().parent.parent.parent / "unitree_navigation_bringup" / "config" / "profiles"
        if not profiles_dir.is_dir():
            return ["g1", "go2"]
        return sorted(p.stem for p in profiles_dir.glob("*.yaml") if p.is_file())

    def set_bridge_motion_enabled(self, seq: str, enabled: bool) -> Feedback:
        """
        停止或恢复速度桥的最终 Unitree 输出。
        这里只切换 bridge 自己的输出，不取消 action、不停止导航节点。
        """
        request = SetBool.Request()
        request.data = bool(enabled)
        try:
            response = self._call_service(
                self.bridge_motion_enable_client,
                request,
                "/cmd_vel_bridge/set_motion_enabled",
                timeout_sec=2.0,
            )
        except Exception as e:
            self.bridge_motion_enabled = None
            return self._create_feedback(
                seq,
                False,
                f"Failed to change bridge motion output: {str(e)}",
            )

        if not response.success:
            self.bridge_motion_enabled = None
            return self._create_feedback(
                seq,
                False,
                str(response.message),
            )

        self.bridge_motion_enabled = bool(enabled)
        return self._create_feedback(
            seq,
            True,
            (
                "Bridge motion output enabled"
                if enabled
                else "Bridge motion output stopped; zero velocity is being published"
            ),
            {"motion_enabled": bool(enabled)},
        )

    # ============================================================
    # 复合拓扑与地图热切换
    # ============================================================

    def list_composite_topologies(self) -> List[dict]:
        return self.composite_catalog.list()

    def get_composite_topology(self, name: str) -> CompositeTopology:
        return self.composite_catalog.get(name)

    def create_composite_topology(self, seq: str, request: CompositeTopologyCreate) -> Feedback:
        try:
            topology = self.composite_catalog.save(request)
        except Exception as e:
            return self._create_feedback(seq, False, f"Failed to create composite topology: {str(e)}")
        return self._create_feedback(
            seq,
            True,
            f"Composite topology saved: {topology.name}",
            {
                "name": topology.name,
                "node_count": len(topology.nodes),
                "edge_count": len(topology.edges),
                "map_names": [entry.map_name for entry in topology.maps],
            },
        )

    def delete_composite_topology(self, seq: str, name: str) -> Feedback:
        active = getattr(self, "composite_navigation", None)
        if active and active.get("name") == name and active.get("active"):
            return self._create_feedback(seq, False, "Cannot delete an active composite navigation topology.")
        try:
            self.composite_catalog.delete(name)
        except Exception as e:
            return self._create_feedback(seq, False, f"Failed to delete composite topology: {str(e)}")
        return self._create_feedback(seq, True, f"Composite topology deleted: {name}")

    def _set_composite_navigation(self, **updates) -> dict:
        lock = getattr(self, "composite_navigation_lock", None)
        if lock is None:
            self.composite_navigation_lock = threading.Lock()
            lock = self.composite_navigation_lock
        with lock:
            state = dict(getattr(self, "composite_navigation", None) or {})
            state.update(updates)
            state["updated_at"] = datetime.now().isoformat()
            self.composite_navigation = state
            return dict(state)

    def _reserve_composite_navigation(self, **initial_state) -> bool:
        lock = getattr(self, "composite_navigation_lock", None)
        if lock is None:
            self.composite_navigation_lock = threading.Lock()
            lock = self.composite_navigation_lock
        with lock:
            current = getattr(self, "composite_navigation", None)
            if current and current.get("active"):
                return False
            state = dict(initial_state)
            state["active"] = True
            state["updated_at"] = datetime.now().isoformat()
            self.composite_navigation = state
            return True

    def _composite_session_is_active(self, session_id: str) -> bool:
        lock = getattr(self, "composite_navigation_lock", None)
        if lock is None:
            state = getattr(self, "composite_navigation", None)
            return bool(state and state.get("active") and state.get("session_id") == session_id)
        with lock:
            state = getattr(self, "composite_navigation", None)
            return bool(state and state.get("active") and state.get("session_id") == session_id)

    def _update_composite_session(self, session_id: str, **updates) -> bool:
        lock = getattr(self, "composite_navigation_lock", None)
        if lock is None:
            return False
        with lock:
            state = getattr(self, "composite_navigation", None)
            if not state or not state.get("active") or state.get("session_id") != session_id:
                return False
            next_state = dict(state)
            next_state.update(updates)
            next_state["updated_at"] = datetime.now().isoformat()
            self.composite_navigation = next_state
            return True

    def _preload_composite_maps(self, topology: CompositeTopology) -> None:
        for entry in topology.maps:
            request = PreloadMap.Request()
            request.pcd_path = entry.pcd_path
            response = self._call_service(
                self.preload_map_client,
                request,
                "/localizer/preload_map",
                timeout_sec=30.0,
            )
            if not response.success:
                raise RuntimeError(f"Failed to preload '{entry.map_name}': {response.message}")

    @staticmethod
    def _entry_for_map_name(topology: CompositeTopology, map_name: str):
        return next((entry for entry in topology.maps if entry.map_name == map_name), None)

    def _nearest_composite_node(self, topology: CompositeTopology, map_id: str, reference_pose: CompositePose) -> str:
        candidates = [node for node in topology.nodes if node.source_map == map_id]
        if not candidates:
            raise ValueError(f"Composite map '{map_id}' has no nodes")
        return min(
            candidates,
            key=lambda node: math.sqrt(
                (node.x - reference_pose.x) ** 2 +
                (node.y - reference_pose.y) ** 2 +
                (node.z - reference_pose.z) ** 2
            ),
        ).name

    def start_composite_navigation(
        self,
        seq: str,
        name: str,
        target: CompositeNavigationTarget,
    ) -> Feedback:
        if self.navigation_manager.current_state() is None:
            return self._create_feedback(seq, False, "Start managed topological navigation on a component map first.")
        if getattr(self, "active_localizer_mode", None) != "managed":
            return self._create_feedback(seq, False, "Composite hot switching requires managed localizer mode.")
        if goal_is_active(self.current_goal_handle, self.current_goal_node_name):
            return self._create_feedback(seq, False, "A navigation goal is already active.")
        if getattr(self, "composite_navigation", None) and self.composite_navigation.get("active"):
            return self._create_feedback(seq, False, "Composite navigation is already active.")
        if self.state not in (SystemState.LOCALIZATION_COMPLETE, SystemState.NAVIGATION):
            return self._create_feedback(seq, False, "Relocalization must be locked before composite navigation.")

        session_id = ""
        try:
            topology = self.composite_catalog.get(name)
            if self.composite_catalog.is_stale(topology):
                raise ValueError("Composite topology is stale; regenerate it from the current source maps")
            current_entry = self._entry_for_map_name(topology, self.active_navigation_map_name or "")
            if current_entry is None:
                raise ValueError("Active navigation map is not part of this composite topology")
            target_entry = map_for_node(topology, target.target_node)
            current_position = self.get_current_position()
            reference_pose = transform_pose(
                current_entry.transform_to_reference,
                CompositePose(
                    x=current_position.x, y=current_position.y, z=current_position.z,
                    roll=current_position.roll, pitch=current_position.pitch, yaw=current_position.yaw,
                ),
            )
            start_node = target.start_node or self._nearest_composite_node(topology, current_entry.id, reference_pose)
            if map_for_node(topology, start_node).id != current_entry.id:
                raise ValueError("Composite start node must belong to the active navigation map")
            path = plan_composite_path(topology, start_node, target.target_node)
            session_id = str(time.time_ns())
            if not self._reserve_composite_navigation(
                session_id=session_id,
                name=name,
                status="PRELOADING",
                current_map_id=current_entry.id,
                current_map_name=current_entry.map_name,
                target_node=target.target_node,
                planned_nodes=path,
                bridge_was_enabled=bool(self.bridge_motion_enabled),
                error=None,
            ):
                return self._create_feedback(
                    seq, False, "Composite navigation is already active.")
            self._preload_composite_maps(topology)

            switch_index = next(
                (index for index in range(len(path) - 1)
                 if map_for_node(topology, path[index]).id != map_for_node(topology, path[index + 1]).id),
                None,
            )
            first_target = target.target_node if switch_index is None else path[switch_index]
            if not self._update_composite_session(
                session_id,
                status="NAVIGATING_TO_TARGET" if switch_index is None else "NAVIGATING_TO_SWITCH",
                active_action_composite_node=first_target,
                switch_index=switch_index,
            ):
                return self._create_feedback(
                    seq, False, "Composite navigation was stopped during map preload.")
            feedback = self._send_navigation_goal(
                seq, source_node_name(topology, first_target), session_id)
            if feedback.feedback != int(FeedbackStatus.SUCCESS):
                self._fail_composite_navigation(feedback.notice, session_id)
                return feedback
        except Exception as e:
            if session_id:
                self._fail_composite_navigation(str(e), session_id)
            return self._create_feedback(seq, False, f"Failed to start composite navigation: {str(e)}")

        return self._create_feedback(
            seq,
            True,
            f"Composite navigation started: {name} -> {target.target_node}",
            {"planned_nodes": path, "current_map": current_entry.map_name, "target_map": target_entry.map_name},
        )

    def _fail_composite_navigation(self, message: str, session_id: Optional[str] = None) -> None:
        if session_id is not None and not self._composite_session_is_active(session_id):
            return
        try:
            self._publish_zero_cmd()
        except Exception:
            pass
        if getattr(self, "bridge_motion_enabled", None) is True:
            try:
                self.set_bridge_motion_enabled(self._generate_seq(), False)
            except Exception:
                self.bridge_motion_enabled = None
        if session_id is None:
            self._set_composite_navigation(active=False, status="FAILED", error=message)
        else:
            self._update_composite_session(
                session_id, active=False, status="FAILED", error=message)

    def _handle_composite_action_success(
        self, composite_session_id: Optional[str] = None
    ) -> bool:
        session = getattr(self, "composite_navigation", None)
        if not session or not session.get("active"):
            return False
        if composite_session_id is not None and session.get("session_id") != composite_session_id:
            return False
        session_id = str(session.get("session_id", ""))
        if session.get("status") == "NAVIGATING_TO_TARGET":
            if session_id:
                self._update_composite_session(
                    session_id, active=False, status="SUCCEEDED", error=None)
            else:
                self._set_composite_navigation(active=False, status="SUCCEEDED", error=None)
            return False
        if session.get("status") != "NAVIGATING_TO_SWITCH":
            return False
        if session_id and not self._update_composite_session(
            session_id, status="SWITCH_STOPPED"
        ):
            return False
        threading.Thread(target=self._execute_composite_map_switch, daemon=True).start()
        return True

    @staticmethod
    def _planar_pose_delta(first: CurrentPosition, second: CurrentPosition) -> Tuple[float, float]:
        yaw_delta = math.atan2(
            math.sin(second.yaw - first.yaw),
            math.cos(second.yaw - first.yaw),
        )
        return math.hypot(second.x - first.x, second.y - first.y), abs(yaw_delta)

    def _log_composite_switch(self, level: str, message: str) -> None:
        node = getattr(self, "node", None)
        logger = node.get_logger() if node is not None else None
        log = getattr(logger, level, None) if logger is not None else None
        if log is not None:
            log(message)

    def _wait_for_composite_switch_settle(
        self,
        session_id: str,
        timeout_sec: float = COMPOSITE_SWITCH_SETTLE_TIMEOUT_SEC,
    ) -> CurrentPosition:
        deadline = time.monotonic() + timeout_sec
        stable_since: Optional[float] = None
        stable_pose: Optional[CurrentPosition] = None
        while time.monotonic() < deadline:
            if not self._composite_session_is_active(session_id):
                raise RuntimeError("Composite navigation stopped while waiting for the robot to settle")
            self._publish_zero_cmd()
            current = self.get_current_odom_position()
            now = time.monotonic()
            if stable_pose is None:
                stable_pose = current
                stable_since = now
            else:
                translation, yaw = self._planar_pose_delta(stable_pose, current)
                if (
                    translation > COMPOSITE_SWITCH_SETTLE_TRANSLATION_M or
                    yaw > COMPOSITE_SWITCH_SETTLE_YAW_RAD
                ):
                    stable_pose = current
                    stable_since = now
                elif stable_since is not None and now - stable_since >= COMPOSITE_SWITCH_SETTLE_HOLD_SEC:
                    self._log_composite_switch(
                        "info",
                        "[composite_switch] session=%s settled hold=%.2fs translation=%.3fm yaw=%.2fdeg" % (
                            session_id,
                            now - stable_since,
                            translation,
                            yaw * 180.0 / math.pi,
                        )
                    )
                    return self.get_current_position()
            time.sleep(COMPOSITE_SWITCH_SETTLE_SAMPLE_SEC)
        raise TimeoutError("Timed out waiting for the robot pose to settle before map switching")

    def _quality_reports_after(self, sequence: int) -> List[dict]:
        lock = getattr(self, "localization_quality_lock", None)
        history = getattr(self, "localization_quality_history", None)
        if lock is None or history is None:
            latest = getattr(self, "latest_localization_quality", None)
            return [dict(latest)] if latest and int(latest.get("sequence", 0)) > sequence else []
        with lock:
            return [dict(item) for item in history if int(item.get("sequence", 0)) > sequence]

    def _wait_for_relocalization_and_quality(
        self,
        previous_sequence: int,
        timeout_sec: float = COMPOSITE_SWITCH_RELOCALIZE_TIMEOUT_SEC,
        healthy_hold_sec: float = COMPOSITE_SWITCH_TRACKING_HOLD_SEC,
    ) -> dict:
        deadline = time.monotonic() + timeout_sec
        relocalization_locked = False
        relocalize_sequence: Optional[int] = None
        healthy_since: Optional[float] = None
        last_sequence = previous_sequence
        while time.monotonic() < deadline:
            request = IsValid.Request()
            request.code = 0
            try:
                response = self._call_service(
                    self.relocalize_check_client, request, "/localizer/relocalize_check", timeout_sec=2.0)
                relocalization_locked = bool(response.valid)
            except TimeoutError:
                relocalization_locked = False
            for quality in self._quality_reports_after(last_sequence):
                sequence = int(quality.get("sequence", 0))
                last_sequence = max(last_sequence, sequence)
                mode = int(quality.get("mode", -1))
                accepted = bool(quality.get("accepted", False))
                if relocalize_sequence is None:
                    if mode != int(LocalizationQuality.MODE_RELOCALIZE):
                        continue
                    if not accepted:
                        raise RuntimeError(
                            "Relocalization rejected: " +
                            str(quality.get("reason") or "alignment rejected")
                        )
                    relocalize_sequence = sequence
                    healthy_since = None
                    continue
                if sequence <= relocalize_sequence or mode != int(LocalizationQuality.MODE_TRACKING):
                    continue
                tracking_healthy = (
                    accepted and
                    int(quality.get("state", 0)) == int(LocalizationQuality.STATE_HEALTHY)
                )
                if tracking_healthy:
                    if healthy_since is None:
                        healthy_since = float(quality.get("received_at", time.monotonic()))
                else:
                    healthy_since = None

            now = time.monotonic()
            latest = getattr(self, "latest_localization_quality", None) or {}
            latest_tracking_fresh = (
                relocalize_sequence is not None and
                int(latest.get("sequence", 0)) > relocalize_sequence and
                int(latest.get("mode", -1)) == int(LocalizationQuality.MODE_TRACKING) and
                int(latest.get("state", 0)) == int(LocalizationQuality.STATE_HEALTHY) and
                bool(latest.get("accepted", False)) and
                now - float(latest.get("received_at", 0.0)) < 2.0
            )
            if (
                relocalization_locked and latest_tracking_fresh and
                healthy_since is not None and now - healthy_since >= healthy_hold_sec
            ):
                return {
                    "relocalize_sequence": relocalize_sequence,
                    "tracking_sequence": int(latest.get("sequence", 0)),
                    "healthy_hold_sec": now - healthy_since,
                }
            time.sleep(0.10)
        latest = getattr(self, "latest_localization_quality", None) or {}
        raise TimeoutError(
            "Timed out waiting for this relocalization result and sustained healthy tracking: "
            "locked=%s relocalize_sequence=%s last_sequence=%d "
            "latest_mode=%s latest_state=%s latest_accepted=%s latest_reason=%s" % (
                relocalization_locked,
                relocalize_sequence,
                last_sequence,
                latest.get("mode"),
                latest.get("state"),
                latest.get("accepted"),
                latest.get("reason") or "none",
            )
        )

    def _execute_composite_map_switch(self) -> None:
        session_id = ""
        try:
            session = dict(self.composite_navigation or {})
            session_id = str(session.get("session_id", ""))
            if not session_id or not self._composite_session_is_active(session_id):
                return
            topology = self.composite_catalog.get(session["name"])
            path = list(session["planned_nodes"])
            switch_index = int(session["switch_index"])
            source_entry = map_for_node(topology, path[switch_index])
            target_entry = map_for_node(topology, path[switch_index + 1])
            if session.get("bridge_was_enabled"):
                stopped = self.set_bridge_motion_enabled(self._generate_seq(), False)
                if stopped.feedback != int(FeedbackStatus.SUCCESS):
                    raise RuntimeError(stopped.notice)
                if not self._composite_session_is_active(session_id):
                    return
            self._publish_zero_cmd()

            if not self._update_composite_session(
                session_id, status="WAITING_FOR_SETTLE"
            ):
                return
            settled = self._wait_for_composite_switch_settle(session_id)
            settled_pose = CompositePose(
                x=settled.x, y=settled.y, z=settled.z,
                roll=settled.roll, pitch=settled.pitch, yaw=settled.yaw,
            )
            arrival_residual = switch_arrival_residual(
                topology,
                path[switch_index],
                settled_pose,
            )
            if (
                arrival_residual.distance_xy >
                COMPOSITE_SWITCH_MAX_ARRIVAL_RESIDUAL_XY_M or
                abs(arrival_residual.yaw) >
                COMPOSITE_SWITCH_MAX_ARRIVAL_RESIDUAL_YAW_RAD
            ):
                raise RuntimeError(
                    "Composite switch arrival residual is outside configured limits: "
                    "distance=%.3fm yaw=%.2fdeg (limit=%.3fm / %.2fdeg)" % (
                        arrival_residual.distance_xy,
                        arrival_residual.yaw * 180.0 / math.pi,
                        COMPOSITE_SWITCH_MAX_ARRIVAL_RESIDUAL_XY_M,
                        COMPOSITE_SWITCH_MAX_ARRIVAL_RESIDUAL_YAW_RAD *
                        180.0 / math.pi,
                    )
                )
            target_pose = switch_target_anchor_pose(
                topology, path[switch_index + 1])
            self._log_composite_switch(
                "info",
                "[composite_switch] session=%s source=%s target=%s seed="
                "(x=%.3f y=%.3f z=%.3f roll=%.2fdeg pitch=%.2fdeg yaw=%.2fdeg) "
                "residual=(x=%.3fm y=%.3fm yaw=%.2fdeg)" % (
                    session_id,
                    source_entry.map_name,
                    target_entry.map_name,
                    target_pose.x,
                    target_pose.y,
                    target_pose.z,
                    target_pose.roll * 180.0 / math.pi,
                    target_pose.pitch * 180.0 / math.pi,
                    target_pose.yaw * 180.0 / math.pi,
                    arrival_residual.local_x,
                    arrival_residual.local_y,
                    arrival_residual.yaw * 180.0 / math.pi,
                )
            )

            last_error = ""
            recovery = None
            for attempt in range(1, COMPOSITE_SWITCH_MAX_ATTEMPTS + 1):
                previous_sequence = int(
                    (getattr(self, "latest_localization_quality", None) or {}).get("sequence", 0)
                )
                if not self._update_composite_session(
                    session_id,
                    status="RELOCALIZING",
                    target_map_name=target_entry.map_name,
                    relocalization_attempt=attempt,
                    relocalization_attempts=COMPOSITE_SWITCH_MAX_ATTEMPTS,
                    last_relocalization_error=None,
                ):
                    return
                self._log_composite_switch(
                    "info",
                    "[composite_switch] session=%s attempt=%d/%d baseline_sequence=%d" % (
                        session_id, attempt, COMPOSITE_SWITCH_MAX_ATTEMPTS, previous_sequence
                    )
                )

                request = Relocalize.Request()
                request.pcd_path = target_entry.pcd_path
                request.x = float(target_pose.x)
                request.y = float(target_pose.y)
                request.z = float(target_pose.z)
                request.use_z = True
                request.use_roll_pitch = True
                request.yaw = float(target_pose.yaw)
                request.pitch = float(target_pose.pitch)
                request.roll = float(target_pose.roll)
                response = self._call_service(
                    self.relocalize_client,
                    request,
                    "/localizer/relocalize",
                    timeout_sec=COMPOSITE_SWITCH_RELOCALIZE_SERVICE_TIMEOUT_SEC,
                )
                if not response.success:
                    last_error = response.message
                else:
                    self.state = SystemState.RELOCATION_OPEN
                    if not self._update_composite_session(
                        session_id, status="QUALITY_RECOVERY"
                    ):
                        return
                    try:
                        recovery = self._wait_for_relocalization_and_quality(previous_sequence)
                        last_error = ""
                        self._log_composite_switch(
                            "info",
                            "[composite_switch] session=%s attempt=%d success "
                            "relocalize_sequence=%d tracking_sequence=%d healthy_hold=%.2fs" % (
                                session_id,
                                attempt,
                                recovery["relocalize_sequence"],
                                recovery["tracking_sequence"],
                                recovery["healthy_hold_sec"],
                            )
                        )
                        break
                    except (RuntimeError, TimeoutError) as error:
                        last_error = str(error)

                self._log_composite_switch(
                    "warning",
                    "[composite_switch] session=%s attempt=%d/%d failed: %s" % (
                        session_id, attempt, COMPOSITE_SWITCH_MAX_ATTEMPTS, last_error
                    )
                )
                if not self._update_composite_session(
                    session_id, last_relocalization_error=last_error
                ):
                    return
                if attempt < COMPOSITE_SWITCH_MAX_ATTEMPTS:
                    self._publish_zero_cmd()
                    self._log_composite_switch(
                        "warning",
                        "[composite_switch] session=%s retrying with recorded target pose "
                        "(x=%.3f y=%.3f z=%.3f roll=%.2fdeg pitch=%.2fdeg yaw=%.2fdeg)" % (
                            session_id,
                            target_pose.x,
                            target_pose.y,
                            target_pose.z,
                            target_pose.roll * 180.0 / math.pi,
                            target_pose.pitch * 180.0 / math.pi,
                            target_pose.yaw * 180.0 / math.pi,
                        ),
                    )
                    time.sleep(COMPOSITE_SWITCH_SETTLE_SAMPLE_SEC)

            if recovery is None:
                raise RuntimeError(
                    "Map-switch relocalization failed after %d attempts: %s" % (
                        COMPOSITE_SWITCH_MAX_ATTEMPTS, last_error or "no healthy tracking"
                    )
                )
            if not self._composite_session_is_active(session_id):
                return

            topology_request = SetTopologyFile.Request()
            topology_request.topology_path = target_entry.topology_path
            topology_response = self._call_service(
                self.topo_set_topology_client,
                topology_request,
                "/topo_nav/set_topology_file",
                timeout_sec=3.0,
            )
            if not topology_response.success:
                raise RuntimeError(topology_response.message)
            if not self._composite_session_is_active(session_id):
                return

            with self.composite_navigation_lock:
                active_session = getattr(self, "composite_navigation", None)
                if (
                    not active_session
                    or not active_session.get("active")
                    or active_session.get("session_id") != session_id
                ):
                    return
                self._load_topology_context(target_entry.map_name)
                self.active_navigation_map_name = target_entry.map_name
                self.active_navigation_topology_path = Path(target_entry.topology_path)
                self.selected_map_name = target_entry.map_name
                self.selected_map_path = Path(target_entry.pcd_path)
                self.last_map_name = target_entry.map_name
                self.last_map_dir = Path(target_entry.map_dir)
                self.last_map_path = Path(target_entry.pcd_path)
                self.state = SystemState.LOCALIZATION_COMPLETE
                next_state = dict(active_session)
                next_state.update(
                    status="SWITCHING_VISUAL_SESSION",
                    current_map_id=target_entry.id,
                    current_map_name=target_entry.map_name,
                    active_action_composite_node=session["target_node"],
                    updated_at=datetime.now().isoformat(),
                )
                self.composite_navigation = next_state

            if not self._composite_session_is_active(session_id):
                return
            self._restart_navigation_visual_session()
            if not self._update_composite_session(
                session_id, status="NAVIGATING_TO_TARGET"
            ):
                self._end_navigation_visual_session()
                return

            if session.get("bridge_was_enabled"):
                if not self._composite_session_is_active(session_id):
                    return
                resumed = self.set_bridge_motion_enabled(self._generate_seq(), True)
                if resumed.feedback != int(FeedbackStatus.SUCCESS):
                    raise RuntimeError(resumed.notice)
                if not self._composite_session_is_active(session_id):
                    try:
                        self.set_bridge_motion_enabled(self._generate_seq(), False)
                    except Exception:
                        self.bridge_motion_enabled = None
                    return
            feedback = self._send_navigation_goal(
                self._generate_seq(), source_node_name(topology, session["target_node"]), session_id)
            if feedback.feedback != int(FeedbackStatus.SUCCESS):
                raise RuntimeError(feedback.notice)
        except Exception as e:
            self._fail_composite_navigation(str(e), session_id or None)

    def _can_send_navigation_goal(self, composite_session_id: Optional[str] = None) -> Tuple[bool, str]:
        """
        导航 goal 的安全前置检查。
        """
        if self.navigation_manager.current_state() is None:
            return False, "Start navigation launch before sending goals."
        if goal_is_active(self.current_goal_handle, self.current_goal_node_name):
            return False, "A navigation goal is already running. Wait for it to finish, pause it, or stop navigation first."
        composite_session = getattr(self, "composite_navigation", None)
        if composite_session and composite_session.get("active"):
            if composite_session.get("session_id") != composite_session_id:
                return False, "Composite navigation is active; wait for it to finish or stop navigation first."
        if self.state not in (SystemState.LOCALIZATION_COMPLETE, SystemState.NAVIGATION):
            return False, "Run relocalization init and check lock before sending navigation goals."
        try:
            self.get_current_position()
        except Exception as e:
            return False, f"Cannot confirm map->body pose before navigation: {str(e)}"
        return True, ""

    def _clear_active_task_sequence(self) -> None:
        """
        清空当前任务队列。
        """
        self.active_task_queue.clear()
        self.active_task_loop_nodes.clear()
        self.active_task_loop = False

    def _next_task_node(self) -> Optional[str]:
        """
        取任务队列里的下一个拓扑点。
        """
        if self.active_task_queue:
            return self.active_task_queue.pop(0)
        if self.active_task_loop and self.active_task_loop_nodes:
            self.active_task_queue = list(self.active_task_loop_nodes)
            return self.active_task_queue.pop(0)
        return None

    def _sync_topology_runtime(self) -> None:
        """
        通知 C++ 拓扑导航节点重载当前地图的 topology.json。
        Web 端编辑点、边、任务后会保存 JSON；发目标前同步一次，避免运行节点使用旧图。
        """
        runtime_map_name = getattr(self, "active_navigation_map_name", None) or self.topology_map_name
        if runtime_map_name:
            self._ensure_topology_context(runtime_map_name)
        else:
            self._ensure_topology_context()
        if self.topology_path is None:
            raise ValueError("Topology path is not available.")
        active_topology_path = getattr(self, "active_navigation_topology_path", None)
        if active_topology_path and self.topology_path != active_topology_path:
            self._load_topology_context(getattr(self, "active_navigation_map_name", None) or self.topology_map_name)
        request = SetTopologyFile.Request()
        request.topology_path = str(self.topology_path)
        response = self._call_service(
            self.topo_set_topology_client,
            request,
            "/topo_nav/set_topology_file",
            timeout_sec=2.0,
        )
        if not response.success:
            raise RuntimeError(response.message)

    def _send_navigation_goal(
        self,
        seq: str,
        node_name: str,
        composite_session_id: Optional[str] = None,
    ) -> Feedback:
        """
        向自定义拓扑导航 action 发送一个目标节点。
        """
        can_send, reason = self._can_send_navigation_goal(composite_session_id)
        if not can_send:
            return self._create_feedback(seq, False, reason)

        try:
            self._sync_topology_runtime()
        except Exception as e:
            return self._create_feedback(seq, False, f"Failed to sync topology runtime: {str(e)}")

        if node_name not in self.nodes:
            return self._create_feedback(seq, False, f"Node '{node_name}' not found")

        # 确认拓扑导航 action server 是否存在。
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            return self._create_feedback(
                seq,
                False,
                "Topology action server '/navigate_to_node' not available. Check whether unitree_topo_nav is running.",
            )

        goal = NavigateToNode.Goal()
        goal.target_node = node_name
        goal.loop = False

        self._begin_navigation_visual_session()

        # 异步发送目标，避免阻塞 FastAPI。
        send_future = self.nav_client.send_goal_async(
            goal,
            feedback_callback=lambda message: self._nav_feedback_callback(
                message, composite_session_id),
        )
        send_future.add_done_callback(
            lambda future: self._nav_goal_response_callback(
                future, composite_session_id))

        self.state = SystemState.NAVIGATION
        self.current_goal_node_name = node_name
        self.paused_goal_node_name = None
        self._set_navigation_status(
            active=True,
            state="sent",
            goal_node=node_name,
            target_node=node_name,
            current_node=None,
            distance_remaining=None,
            obstacle_wait_count=0,
            message="NavigateToNode goal sent; waiting for action acceptance.",
            planned_nodes=[],
        )

        return self._create_feedback(
            seq,
            True,
            f"NavigateToNode sent: target_node='{node_name}'",
        )

    def navigate_single_node(self, seq: str, node_name: str) -> Feedback:
        """
        单点导航。

        Web:
        POST /api/nav/single
        {"node_name": "p1"}

        ROS2:
        调用自定义 /navigate_to_node action
        """
        self._clear_active_task_sequence()
        return self._send_navigation_goal(seq, node_name)

    def _nav_goal_response_callback(
        self, future, composite_session_id: Optional[str] = None
    ):
        """
        拓扑导航 action 接受/拒绝目标时的回调。
        """
        if composite_session_id is not None and not self._composite_session_is_active(
            composite_session_id
        ):
            try:
                stale_goal_handle = future.result()
                if stale_goal_handle.accepted:
                    stale_goal_handle.cancel_goal_async()
            except Exception:
                pass
            return
        try:
            goal_handle = future.result()

            if not goal_handle.accepted:
                seq = self._generate_seq()
                if composite_session_id is not None:
                    self._fail_composite_navigation(
                        "Topology navigation goal rejected", composite_session_id)
                self.current_goal_handle = None
                self.current_goal_node_name = None
                self._clear_active_task_sequence()
                self._end_navigation_visual_session()
                self._set_navigation_status(
                    active=False,
                    state="rejected",
                    message="Topology navigation goal rejected",
                )
                self._create_feedback(seq, False, "Topology navigation goal rejected")
                return

            self.current_goal_handle = goal_handle

            seq = self._generate_seq()
            self._set_navigation_status(
                active=True,
                state="accepted",
                message="Topology navigation goal accepted",
            )
            self._create_feedback(seq, True, "Topology navigation goal accepted")

            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(
                lambda result: self._nav_result_callback(
                    result, composite_session_id))

        except Exception as e:
            seq = self._generate_seq()
            if composite_session_id is not None:
                self._fail_composite_navigation(
                    f"Topology navigation goal response error: {str(e)}",
                    composite_session_id,
                )
            self.current_goal_handle = None
            self.current_goal_node_name = None
            self._clear_active_task_sequence()
            self._end_navigation_visual_session()
            self._set_navigation_status(
                active=False,
                state="goal_response_error",
                message=f"Topology navigation goal response error: {str(e)}",
            )
            self._create_feedback(seq, False, f"Topology navigation goal response error: {str(e)}")

    def _nav_feedback_callback(
        self, feedback_msg, composite_session_id: Optional[str] = None
    ):
        """
        拓扑导航过程中的反馈。
        第一版不频繁写 feedback_history，避免刷太多。
        后面可以在这里更新当前剩余距离。
        """
        if composite_session_id is not None and not self._composite_session_is_active(
            composite_session_id
        ):
            return
        feedback = feedback_msg.feedback
        self._set_navigation_status(
            active=True,
            state=str(getattr(feedback, "state", "")),
            current_node=str(getattr(feedback, "current_node", "")),
            target_node=str(getattr(feedback, "target_node", "")),
            distance_remaining=float(getattr(feedback, "distance_remaining", 0.0)),
            obstacle_wait_count=int(getattr(feedback, "obstacle_wait_count", 0)),
            message="Topology navigation feedback updated.",
        )

    def _nav_result_callback(
        self, future, composite_session_id: Optional[str] = None
    ):
        """
        拓扑导航结束时的回调。
        """
        if composite_session_id is not None and not self._composite_session_is_active(
            composite_session_id
        ):
            return
        try:
            result = future.result().result
            seq = self._generate_seq()
            self.current_goal_handle = None
            self.current_goal_node_name = None

            if not result.success:
                if composite_session_id is not None:
                    self._fail_composite_navigation(
                        str(result.message), composite_session_id)
                self._clear_active_task_sequence()
                self._end_navigation_visual_session()
                result_message = str(result.message)
                navigation_failure_state = self._navigation_failure_state_from_message(result_message)
                self.state = (
                    SystemState.IDLE
                    if navigation_failure_state
                    in ("localization_lost", "odom_fault", "pose_inconsistent")
                    else SystemState.LOCALIZATION_COMPLETE
                )
                self._set_navigation_status(
                    active=False,
                    state=navigation_failure_state,
                    current_node=None,
                    target_node=None,
                    distance_remaining=0.0,
                    message=result_message,
                    planned_nodes=list(result.planned_nodes),
                )
                self._create_feedback(
                    seq,
                    False,
                    f"Topology navigation failed: {result_message}",
                    {"planned_nodes": list(result.planned_nodes)},
                )
                return

            if self._handle_composite_action_success(composite_session_id):
                self.state = SystemState.LOCALIZATION_COMPLETE
                self._set_navigation_status(
                    active=False,
                    state="map_switch_stopped",
                    current_node=None,
                    target_node=None,
                    distance_remaining=0.0,
                    message="Composite route reached the common point; map switch is running.",
                    planned_nodes=list(result.planned_nodes),
                )
                self._create_feedback(
                    seq,
                    True,
                    "Composite route reached the common point; map switch is running.",
                    {"planned_nodes": list(result.planned_nodes)},
                )
                return

            next_node = self._next_task_node()
            if next_node:
                self._set_navigation_status(
                    active=True,
                    state="switching_to_next_waypoint",
                    message=f"{result.message}. Continue to '{next_node}'.",
                    planned_nodes=list(result.planned_nodes),
                )
                self._create_feedback(seq, True, f"Topology waypoint finished: {result.message}. Continue to '{next_node}'.")
                self._send_navigation_goal(self._generate_seq(), next_node)
                return

            self._clear_active_task_sequence()
            self._end_navigation_visual_session()
            self.state = (
                SystemState.LOCALIZATION_COMPLETE
                if self.navigation_manager.current_state() is not None
                else SystemState.IDLE
            )
            self._set_navigation_status(
                active=False,
                state="succeeded",
                current_node=None,
                target_node=None,
                distance_remaining=0.0,
                message=str(result.message),
                planned_nodes=list(result.planned_nodes),
            )
            self._create_feedback(
                seq,
                bool(result.success),
                f"Topology navigation finished: {result.message}",
                {"planned_nodes": list(result.planned_nodes)},
            )
        except Exception as e:
            seq = self._generate_seq()
            if composite_session_id is not None:
                self._fail_composite_navigation(
                    f"Topology navigation result error: {str(e)}",
                    composite_session_id,
                )
            self.state = SystemState.ERROR
            self._clear_active_task_sequence()
            self._end_navigation_visual_session()
            self._set_navigation_status(
                active=False,
                state="result_error",
                message=f"Topology navigation result error: {str(e)}",
            )
            self._create_feedback(seq, False, f"Topology navigation result error: {str(e)}")

    def navigate_multi_once(self, seq: str, node_names: List[str]) -> Feedback:
        """
        多点单次导航。
        """
        if not node_names:
            return self._create_feedback(seq, False, "Node list is empty")

        missing = [name for name in node_names if name not in self.nodes]
        if missing:
            return self._create_feedback(seq, False, f"Nodes not found: {missing}")

        self.active_task_queue = list(node_names[1:])
        self.active_task_loop_nodes = []
        self.active_task_loop = False
        feedback = self._send_navigation_goal(seq, node_names[0])
        if feedback.feedback != int(FeedbackStatus.SUCCESS):
            self._clear_active_task_sequence()
        return feedback

    def navigate_multi_loop(self, seq: str, node_names: List[str]) -> Feedback:
        """
        多点循环导航。
        """
        if not node_names:
            return self._create_feedback(seq, False, "Node list is empty")

        missing = [name for name in node_names if name not in self.nodes]
        if missing:
            return self._create_feedback(seq, False, f"Nodes not found: {missing}")

        self.active_task_queue = list(node_names[1:])
        self.active_task_loop_nodes = list(node_names)
        self.active_task_loop = True
        feedback = self._send_navigation_goal(seq, node_names[0])
        if feedback.feedback != int(FeedbackStatus.SUCCESS):
            self._clear_active_task_sequence()
        return feedback

    def pause_navigation(self, seq: str) -> Feedback:
        """
        暂停导航。

        对当前拓扑导航 goal 发 cancel，并保存目标节点供 resume 重新发送。
        """
        if self.current_goal_handle is None and not self.current_goal_node_name:
            return self._create_feedback(seq, False, "No active topology goal to pause.")
        self.paused_goal_node_name = self.current_goal_node_name
        if self.current_goal_handle is not None:
            try:
                self.current_goal_handle.cancel_goal_async()
            except Exception as e:
                return self._create_feedback(seq, False, f"Cancel topology goal failed: {str(e)}")
        self._publish_zero_cmd()
        self.current_goal_handle = None
        self.current_goal_node_name = None
        self._set_navigation_status(
            active=False,
            state="paused",
            message="Topology goal cancel requested and zero /cmd_vel published.",
        )
        return self._create_feedback(seq, True, "Navigation paused. Topology goal cancel requested and zero /cmd_vel published.")

    def resume_navigation(self, seq: str) -> Feedback:
        """
        恢复导航。
        重新发送暂停前保存的目标节点。
        """
        if not self.paused_goal_node_name:
            return self._create_feedback(seq, False, "No paused topology goal to resume.")
        return self._send_navigation_goal(seq, self.paused_goal_node_name)

    def return_to_start(self, seq: str) -> Feedback:
        """
        返回起点。
        第一版默认返回第一个记录的节点。
        """
        if not self.nodes:
            return self._create_feedback(seq, False, "No waypoint available")

        first_node_name = list(self.nodes.keys())[0]
        return self.navigate_single_node(seq, first_node_name)

    def stop_all(self, seq: str) -> Feedback:
        """
        停止所有功能。

        做两件事：
        1. 如果有当前拓扑导航 goal，尝试 cancel
        2. 发布 0 速度
        """
        composite_lock = getattr(self, "composite_navigation_lock", None)
        if composite_lock is None:
            self.composite_navigation = None
        else:
            with composite_lock:
                self.composite_navigation = None

        if self.current_goal_handle is not None:
            try:
                self.current_goal_handle.cancel_goal_async()
            except Exception as e:
                self._create_feedback(seq, False, f"Cancel goal failed: {str(e)}")

        self._publish_zero_cmd()
        reloc_result = self.relocalization_manager.stop()
        nav_result = self.navigation_manager.stop()
        mapping_result = self.mapping_manager.stop()
        self.current_goal_handle = None
        self.current_goal_node_name = None
        self.paused_goal_node_name = None
        self._clear_active_task_sequence()
        self.teach_session = None
        self.active_navigation_map_name = None
        self.active_navigation_topology_path = None
        self.active_localizer_mode = None
        self.bridge_motion_enabled = None
        self._end_navigation_visual_session()
        self._set_navigation_status(
            active=False,
            state="stopped",
            goal_node=None,
            current_node=None,
            target_node=None,
            distance_remaining=None,
            obstacle_wait_count=0,
            message="Owned launches stopped and zero /cmd_vel published.",
            planned_nodes=[],
        )
        self.state = SystemState.IDLE

        details = {
            "mapping_stopped": mapping_result.was_running,
            "mapping_pid": mapping_result.pid,
            "mapping_log_path": mapping_result.log_path,
            "relocalization_stopped": reloc_result.was_running,
            "relocalization_pid": reloc_result.pid,
            "relocalization_log_path": reloc_result.log_path,
            "navigation_stopped": nav_result.was_running,
            "navigation_pid": nav_result.pid,
            "navigation_log_path": nav_result.log_path,
        }
        return self._create_feedback(seq, True, "Stop command received. Goal cancel requested, zero /cmd_vel published, owned launches stopped.", details)

    # ============================================================
    # 状态和反馈
    # ============================================================

    def get_status(self) -> dict:
        """
        返回系统状态。
        前端状态页会调用这个接口。
        """
        latest = self.feedback_history[-1] if self.feedback_history else None
        frontend_viz = getattr(self, "frontend_viz", None)
        visual_session = (
            frontend_viz.navigation_visual_session_status()
            if frontend_viz is not None
            else {"id": 0, "active": False, "active_id": None}
        )
        visualization_health = frontend_viz.visualization_health() if frontend_viz is not None else {}
        return {
            "state": int(self.state),
            "state_name": self.state.name,
            "node_count": len(self.nodes),
            "edge_count": len(self.edges),
            "index": latest.index if latest else "",
            "feedback": latest.feedback if latest else int(FeedbackStatus.SUCCESS),
            "notice": latest.notice if latest else "ROS backend is running.",
            "mapping_running": self.mapping_manager.current_state() is not None,
            "relocalization_running": self.relocalization_manager.current_state() is not None,
            "navigation_running": self.navigation_manager.current_state() is not None,
            "navigation_backend": "unitree_navigation_bringup",
            "bridge_motion_enabled": getattr(self, "bridge_motion_enabled", None),
            "localization_locked": self.state in (SystemState.LOCALIZATION_COMPLETE, SystemState.NAVIGATION),
            "navigation_status": getattr(self, "navigation_status", self._empty_navigation_status()),
            "navigation_safety": getattr(self, "navigation_safety", None),
            "latest_safety_event": getattr(self, "latest_safety_event", None),
            "latest_localization_quality": getattr(self, "latest_localization_quality", None),
            "composite_navigation": getattr(self, "composite_navigation", None),
            "navigation_visual_session": visual_session,
            "visualization_health": visualization_health,
            "active_navigation_map_name": getattr(self, "active_navigation_map_name", None),
            "active_navigation_topology_path": (
                str(self.active_navigation_topology_path)
                if getattr(self, "active_navigation_topology_path", None)
                else None
            ),
            "localizer_mode": getattr(self, "active_localizer_mode", None),
            "topology_path": str(self.topology_path) if self.topology_path else None,
            "last_map_name": self.last_map_name,
            "last_map_dir": str(self.last_map_dir) if self.last_map_dir else None,
            "last_map_path": str(self.last_map_path) if self.last_map_path else None,
            "selected_map_name": self.selected_map_name,
            "selected_map_path": str(self.selected_map_path) if self.selected_map_path else None,
        }

    def get_feedback_history(self, limit: int = 20) -> List[Feedback]:
        """
        返回最近的反馈记录。
        """
        return self.feedback_history[-limit:]

    # ============================================================
    # 拓扑地图保存/加载
    # ============================================================

    def get_topology_map(self, map_name: Optional[str] = None) -> TopologyMap:
        """
        返回指定地图绑定的完整拓扑地图。
        """
        if map_name:
            topo_map, _, _ = self._read_topology_map_for_map(map_name)
            return topo_map
        elif self.selected_map_name and self.topology_map_name != self.selected_map_name:
            self._load_topology_context(self.selected_map_name)
        return self._topology_snapshot()

    def load_topology_map(self, seq: str, topo_map: TopologyMap) -> Feedback:
        """
        加载拓扑地图。
        """
        requested_map = topo_map.map_name or self.topology_map_name or self.selected_map_name
        try:
            if requested_map:
                safe_name, topology_path = self._topology_file_for_map(requested_map)
            else:
                safe_name, topology_path = None, None
            topo_map = topo_map.copy(update={"map_name": safe_name})
            self._apply_topology_map(topo_map, safe_name, topology_path)
            save_path = self._save_current_topology() if topology_path else None
        except Exception as e:
            return self._create_feedback(seq, False, f"Failed to load topology: {str(e)}")

        return self._create_feedback(
            seq,
            True,
            f"Topology loaded: {len(self.nodes)} nodes, {len(self.edges)} edges, {len(self.tasks)} tasks",
            {"map_name": self.topology_map_name, "topology_path": str(save_path) if save_path else None},
        )

    def save_topology_map(self, seq: str, map_name: Optional[str] = None) -> Feedback:
        """
        显式保存当前拓扑地图。
        """
        try:
            self._ensure_topology_context(map_name)
            save_path = self._save_current_topology()
        except Exception as e:
            return self._create_feedback(seq, False, f"Failed to save topology: {str(e)}")
        return self._create_feedback(
            seq,
            True,
            f"Topology saved: {save_path}",
            {"map_name": self.topology_map_name, "topology_path": str(save_path)},
        )

    def clear_topology_map(self, seq: str, map_name: Optional[str] = None) -> Feedback:
        """
        清空拓扑地图。
        """
        try:
            self._ensure_topology_context(map_name)
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        node_count = len(self.nodes)
        edge_count = len(self.edges)
        task_count = len(self.tasks)

        self.nodes.clear()
        self.edges.clear()
        self.tasks.clear()
        self.last_waypoint = ""
        self.teach_session = None

        try:
            save_path = self._save_current_topology()
        except Exception as e:
            return self._create_feedback(seq, False, f"Topology cleared in memory, but save failed: {str(e)}")

        return self._create_feedback(
            seq,
            True,
            f"Topology cleared: {node_count} nodes, {edge_count} edges, {task_count} tasks removed",
            {"map_name": self.topology_map_name, "topology_path": str(save_path)},
        )

    # ============================================================
    # 任务接口
    # ============================================================

    def create_task(self, task: NavigationTask) -> Feedback:
        """
        创建任务。
        任务绑定当前地图，并自动保存到 topology.json。
        """
        seq = self._generate_seq()
        try:
            self._ensure_topology_context(task.map_name)
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        if task.id in self.tasks:
            return self._create_feedback(seq, False, f"Task '{task.id}' already exists")

        missing = [name for name in task.node_names if name not in self.nodes]
        if missing:
            return self._create_feedback(seq, False, f"Nodes not found: {missing}")

        bound_task = task.copy(update={"map_name": self.topology_map_name})
        self.tasks[task.id] = bound_task
        try:
            save_path = self._save_current_topology()
        except Exception as e:
            return self._create_feedback(seq, False, f"Task created in memory, but topology save failed: {str(e)}")
        return self._create_feedback(
            seq,
            True,
            f"Task '{task.name}' created",
            {"map_name": self.topology_map_name, "topology_path": str(save_path)},
        )

    def get_all_tasks(self, map_name: Optional[str] = None) -> List[NavigationTask]:
        """
        获取所有任务。
        """
        if map_name:
            self._load_topology_context(map_name)
        elif self.selected_map_name and self.topology_map_name != self.selected_map_name:
            self._load_topology_context(self.selected_map_name)
        return list(self.tasks.values())

    def get_task(self, task_id: str):
        """
        获取指定任务。
        main.py 里如果返回 None，会抛 404。
        """
        return self.tasks.get(task_id)

    def update_task(self, task_id: str, task: NavigationTask) -> Feedback:
        """
        更新任务。
        """
        seq = self._generate_seq()
        try:
            self._ensure_topology_context(task.map_name)
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        if task_id not in self.tasks:
            return self._create_feedback(seq, False, f"Task '{task_id}' not found")

        missing = [name for name in task.node_names if name not in self.nodes]
        if missing:
            return self._create_feedback(seq, False, f"Nodes not found: {missing}")

        self.tasks[task_id] = task.copy(update={"map_name": self.topology_map_name})
        try:
            save_path = self._save_current_topology()
        except Exception as e:
            return self._create_feedback(seq, False, f"Task updated in memory, but topology save failed: {str(e)}")
        return self._create_feedback(
            seq,
            True,
            f"Task '{task.name}' updated",
            {"map_name": self.topology_map_name, "topology_path": str(save_path)},
        )

    def delete_task(self, task_id: str) -> Feedback:
        """
        删除任务。
        """
        seq = self._generate_seq()
        try:
            self._ensure_topology_context()
        except Exception as e:
            return self._create_feedback(seq, False, str(e))

        if task_id not in self.tasks:
            return self._create_feedback(seq, False, f"Task '{task_id}' not found")

        del self.tasks[task_id]
        try:
            save_path = self._save_current_topology()
        except Exception as e:
            return self._create_feedback(seq, False, f"Task deleted in memory, but topology save failed: {str(e)}")
        return self._create_feedback(
            seq,
            True,
            f"Task '{task_id}' deleted",
            {"map_name": self.topology_map_name, "topology_path": str(save_path)},
        )

    def execute_task(self, seq: str, task_id: str) -> Feedback:
        """
        执行任务。
        """
        if task_id not in self.tasks:
            return self._create_feedback(seq, False, f"Task '{task_id}' not found")

        task = self.tasks[task_id]
        if task.mode == "loop":
            return self.navigate_multi_loop(seq, task.node_names)
        return self.navigate_multi_once(seq, task.node_names)
