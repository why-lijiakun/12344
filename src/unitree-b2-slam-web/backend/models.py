"""
数据模型定义
"""
from pydantic import BaseModel, Field
from typing import Literal, Optional, List
from enum import IntEnum


class SystemState(IntEnum):
    """系统状态枚举"""
    IDLE = 0
    ERROR = -1
    MAPPING = 2
    NAVIGATION = 3
    RELOCATION_OPEN = 4
    LOCALIZATION_COMPLETE = 5
    NAVIGATION_NODE_OPEN = 6


class FeedbackStatus(IntEnum):
    """反馈状态"""
    FAILURE = 0
    SUCCESS = 1
    WAITING = 2


class Node(BaseModel):
    """拓扑节点"""
    name: str
    x: float
    y: float
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    source_map: Optional[str] = None
    source_node: Optional[str] = None
    is_common_point: Optional[bool] = None
    requires_map_switch: Optional[bool] = None
    switch_point_id: Optional[str] = None


class Edge(BaseModel):
    """拓扑边"""
    name: str
    start_node: str
    end_node: str
    length: float = 0.0
    speed: float = Field(default=0.5, ge=0.0, le=1.0)
    avoid_method: int = Field(default=0, description="0=stop, 1=avoid, 3=replan")
    weight: Optional[float] = Field(default=None, description="拓扑规划权重；为空时 C++ 侧按 length 兼容")
    bidirectional: bool = Field(default=True, description="是否允许反向通行")
    obstacle_policy: str = Field(default="stop_wait", description="边级避障策略")
    gait: str = Field(default="normal", description="步态预留字段")

    class Config:
        extra = "allow"


class Feedback(BaseModel):
    """标准反馈"""
    index: str
    feedback: int  # 0=failure, 1=success, 2=waiting
    state: int
    notice: str
    details: Optional[dict] = None


class PoseInput(BaseModel):
    """位姿输入"""
    x: float
    y: float
    yaw: float


class PathPoint(BaseModel):
    """路径采样点"""
    x: float
    y: float
    z: float = 0.0
    yaw: float = 0.0


class NavigationTarget(BaseModel):
    """导航目标"""
    node_name: str


class NavigationTargets(BaseModel):
    """多节点导航"""
    node_names: List[str]
    mode: str = "loop"  # "loop" or "once"


class NavigationConfig(BaseModel):
    """导航启动配置"""
    map_name: Optional[str] = Field(default=None, description="地图文件夹名；用于从默认地图根目录选择地图")
    save_root: Optional[str] = Field(default=None, description="兼容字段；和 map_name 一起推导地图目录")
    save_dir: Optional[str] = Field(default=None, description="兼容字段；指定地图目录")
    map_path: Optional[str] = Field(default=None, description="地图 PCD/YAML 完整路径；传入后优先使用")
    localizer_mode: Literal["managed", "external"] = Field(
        default="managed",
        description="managed 由 Web 启动并管理 localizer；external 连接终端/RViz 已启动的唯一 localizer",
    )
    robot_profile: str = Field(default="a2", description="localizer/runtime_profiles 下的共享运行 Profile 名称")
    start_g1_bridge: bool = Field(default=True, description="是否启动当前机器人型号对应的 Unitree 速度桥；为 true 时 bringup 同步启动 Task 12 supervisor")
    start_scan_clear: bool = Field(default=True, description="兼容旧字段；自定义拓扑导航第一版不启动 scan_clear")
    nav2_autostart: bool = Field(default=False, description="兼容旧字段；自定义拓扑导航不使用 Nav2 生命周期")
    use_rviz: bool = Field(default=False, description="兼容旧字段；机器狗 Web 部署默认关闭")
    use_sim_time: bool = Field(default=False, description="是否使用仿真时间")
    nav2_params_file: str = Field(default="", description="兼容旧字段；不再传给导航 launch")
    topo_nav_params_file: str = Field(default="", description="可选 unitree_topo_nav 参数文件；空值使用 launch 默认")
    topology_file: str = Field(default="", description="可选拓扑 JSON 路径；空值时使用所选地图目录下 topology.json")


class WaypointsFile(BaseModel):
    """路点文件格式"""
    waypoints: List[Node]
    mode: str = "loop"
    metadata: Optional[dict] = None


class NavigationTask(BaseModel):
    """导航任务"""
    id: str
    name: str
    node_names: List[str]
    mode: str = "loop"  # "loop" or "once"
    created_at: str
    updated_at: Optional[str] = None
    map_name: Optional[str] = Field(default=None, description="任务绑定的地图文件夹名")


class CurrentPosition(BaseModel):
    """当前实时位置"""
    x: float
    y: float
    z: float
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float
    timestamp: str


class TopologyTeachTarget(BaseModel):
    """拓扑示教候选终点"""
    node_name: str = Field(description="候选点名称；真正保存时仍以当前 map->body 位姿为准")
    x: float
    y: float
    z: float = 0.0
    yaw: float = 0.0
    connect_from: Optional[str] = Field(default=None, description="到达后自动连边的起点")
    path_step: float = Field(default=0.25, ge=0.05, le=1.0, description="直线参考路径采样间隔，单位 m")
    obstacle_policy: str = Field(default="stop", description="示教模式固定为遇障停车")


class TopologyTeachConfirm(BaseModel):
    """确认示教打点"""
    node_name: Optional[str] = Field(default=None, description="不传则使用候选点名称")
    connect_from: Optional[str] = Field(default=None, description="不传则使用示教候选目标里的起点")
    create_edge: bool = True
    edge_speed: float = Field(default=0.5, ge=0.0, le=1.0)
    edge_avoid_method: int = Field(default=0, description="保存后的任务边策略：0=stop, 1=avoid, 3=replan")
    target_tolerance: float = Field(default=0.6, ge=0.05, le=3.0, description="确认打点前当前位置到候选终点的最大距离")


class TopologyTeachSession(BaseModel):
    """当前拓扑示教会话"""
    id: str
    map_name: Optional[str]
    status: str
    target_node_name: str
    connect_from: Optional[str] = None
    start_pose: CurrentPosition
    target_pose: Node
    path_points: List[PathPoint]
    obstacle_policy: str = "stop"
    updated_at: str


class TopologyMap(BaseModel):
    """拓扑地图 (用于保存/加载)"""
    map_name: Optional[str] = Field(default=None, description="拓扑绑定的地图文件夹名")
    nodes: List[Node]
    edges: List[Edge]
    tasks: List[NavigationTask] = Field(default_factory=list)
    metadata: Optional[dict] = None


class CompositePose(BaseModel):
    """复合拓扑参考坐标系中的完整 6D 位姿。"""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


class CompositeMapEntry(BaseModel):
    """复合拓扑引用的一张原始地图。"""
    id: Literal["map1", "map2"]
    map_name: str
    map_dir: str
    pcd_path: str
    topology_path: str
    transform_to_reference: CompositePose = Field(default_factory=CompositePose)
    source_signature: str


class CompositeSwitchPoint(BaseModel):
    """两个原始拓扑节点组成的共同物理点。"""
    id: str
    type: Literal["map_switch"] = "map_switch"
    map1_node: str
    map2_node: str
    map1_source_node: str
    map2_source_node: str
    bidirectional: bool = True


class CompositeEdge(Edge):
    """复合图中的原生拓扑边或虚拟地图切换边。"""
    edge_type: Literal["topology", "map_switch"] = "topology"
    source_map: Optional[Literal["map1", "map2"]] = None
    switch_point_id: Optional[str] = None


class CompositeTopology(BaseModel):
    """保存到 composite_topologies/<name>/topology.json 的复合拓扑。"""
    schema_version: int = 1
    name: str
    reference_map: Literal["map1"] = "map1"
    maps: List[CompositeMapEntry]
    switch_points: List[CompositeSwitchPoint]
    nodes: List[Node]
    edges: List[CompositeEdge]
    metadata: Optional[dict] = None


class CompositeTopologyCreate(BaseModel):
    """创建或覆盖复合拓扑。"""
    name: str
    map1_name: str
    map1_anchor_node: str
    map2_name: str
    map2_anchor_node: str


class CompositeNavigationTarget(BaseModel):
    """从当前 managed 导航地图执行到复合节点。"""
    target_node: str
    start_node: Optional[str] = None


class MapInfo(BaseModel):
    """地图文件夹信息"""
    name: str
    dir: str
    pcd_path: str
    yaml_path: Optional[str] = None
    pgm_path: Optional[str] = None
    topology_path: Optional[str] = None
    has_pcd: bool
    has_yaml: bool
    has_pgm: bool
    has_topology: bool = False
    has_patches: bool
    patch_count: int
    size_bytes: int
    modified_at: float


class MapCatalogConfig(BaseModel):
    """地图管理默认配置"""
    project_root: str
    map_root: str
    global_map_name: str
    global_yaml_name: str
    global_pgm_name: str
    map_basename: str
    navigation_launch_file: str


class MapSelection(BaseModel):
    """选择当前导航/重定位地图"""
    map_name: str


class MappingConfig(BaseModel):
    """建图配置"""
    pcdmap_index: List[int] = Field(default_factory=list, description="点云地图索引列表 (sequence<unsigned short>)")
    map_name: Optional[str] = Field(default=None, description="地图名称；未传 save_dir 时会作为生成的地图文件夹名")
    save_root: Optional[str] = Field(default=None, description="地图保存根目录；最终目录为 save_root/map_name")
    save_dir: Optional[str] = Field(default=None, description="地图保存完整目录；传入后优先使用该目录")
    save_patches: bool = Field(default=True, description="是否保存关键帧 patches 和 poses.txt")
    use_lio: bool = Field(default=True, description="是否随 PGO 一起启动 FAST-LIO")
    frontend_visualization: bool = Field(default=True, description="是否启用 Web 前端实时可视化")
    rviz: bool = Field(default=False, description="是否启动本机 RViz；机器狗部署默认关闭")
    lio_config_file: str = Field(default="fastlio_g1.yaml", description="fastlio2/config 下的 FAST-LIO 配置文件名")
    robot_profile: str = Field(default="a2", description="机器人型号 profile，用于推导 lio/pgo 配置文件名")
    pgo_config_file: str = Field(default="pgo_g1.yaml", description="pgo/config 下的 PGO 配置文件名")


class RelocalizationConfig(BaseModel):
    """重定位配置；z 为空时沿用实时 LIO 高度，显式传入时覆盖高度。"""
    pcdmap_index: List[int] = Field(default_factory=list, description="点云地图索引列表 (sequence<unsigned short>)")
    map_name: Optional[str] = Field(default=None, description="地图名称；用于从 save_root/map_name 推导 pgo_global_map.pcd")
    save_root: Optional[str] = Field(default=None, description="地图保存根目录；和 map_name 一起推导 PCD 路径")
    save_dir: Optional[str] = Field(default=None, description="地图保存完整目录；用于推导 pgo_global_map.pcd")
    map_path: Optional[str] = Field(default=None, description="重定位 PCD 地图完整路径；传入后优先使用")
    x: Optional[float] = None
    y: Optional[float] = None
    z: Optional[float] = None
    yaw: Optional[float] = None
    use_localizer_rviz: bool = Field(default=False, description="是否启动本机 localizer RViz；机器狗部署默认关闭")
    use_sim_time: bool = Field(default=False, description="是否使用仿真时间")
    robot_profile: str = Field(default="a2", description="localizer/runtime_profiles 下的共享运行 Profile 名称")


class VisualizationConfig(BaseModel):
    """3D 前端可视化配置"""
    odom_topic: str = Field(default="/fastlio2/lio_odom", description="FAST-LIO Odometry 里程计 topic")
    path_topic: str = Field(default="/fastlio2/lio_path", description="FAST-LIO Path 轨迹 topic")
    cloud_topic: str = Field(default="/fastlio2/viz_world_cloud", description="FAST-LIO 已降采样前端显示点云 topic")
    max_cloud_points: int = Field(default=5000, description="每次 HTTP 返回给浏览器的最大点数")
