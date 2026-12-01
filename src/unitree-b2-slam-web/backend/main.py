"""
FastAPI 后端服务 - Unitree B2 SLAM Web UI
"""
import atexit

from fastapi import FastAPI, UploadFile, File, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from models import (
    Node, Edge, PoseInput, NavigationTarget, NavigationTargets,
    WaypointsFile, Feedback, NavigationTask, CurrentPosition, TopologyMap,
    MappingConfig, RelocalizationConfig, NavigationConfig,
    MapInfo, MapCatalogConfig, MapSelection,
    CompositeNavigationTarget, CompositeTopology, CompositeTopologyCreate,
    TopologyTeachTarget, TopologyTeachConfirm, TopologyTeachSession
)
from ros_adapter import ROS2Adapter
import json
from typing import List, Optional

app = FastAPI(
    title="Unitree B2 SLAM Web API",
    description="Web API for controlling Unitree B2 SLAM and Navigation",
    version="1.0.0"
)

# CORS 配置
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# 初始化真实 ROS2 适配器；导入失败或 ROS 环境缺失时直接暴露错误，不再退回模拟接口。
ros_backend = ROS2Adapter()
backend_name = "ros"
atexit.register(ros_backend.shutdown)


@app.on_event("shutdown")
async def shutdown_ros_backend():
    """FastAPI 正常退出时清理 Web 启动的 ROS launch。"""
    ros_backend.shutdown()


# ==================== 地图管理接口 ====================

@app.get("/api/maps/config", response_model=MapCatalogConfig, tags=["Maps"])
async def get_map_config():
    """获取 Web 地图管理默认配置"""
    return ros_backend.get_map_catalog_config()


@app.get("/api/maps", response_model=List[MapInfo], tags=["Maps"])
async def list_maps():
    """列出默认地图目录下已有地图"""
    return ros_backend.list_maps()


@app.get("/api/maps/{map_name}", response_model=MapInfo, tags=["Maps"])
async def get_map(map_name: str):
    """获取单个地图详情"""
    try:
        return ros_backend.get_map(map_name)
    except FileNotFoundError as e:
        raise HTTPException(status_code=404, detail=str(e))
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.get("/api/maps/{map_name}/preview", tags=["Maps"])
async def preview_map(map_name: str, max_points: int = 100000):
    """加载地图 PCD 供前端 3D 预览"""
    try:
        return ros_backend.load_map_preview(map_name, max_points=max_points)
    except FileNotFoundError as e:
        raise HTTPException(status_code=404, detail=str(e))
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))
    except Exception as e:
        raise HTTPException(status_code=500, detail=f"Failed to preview map: {str(e)}")


@app.post("/api/maps/select", response_model=Feedback, tags=["Maps"])
async def select_map(selection: MapSelection):
    """选择后续导航和重定位默认使用的地图"""
    seq = ros_backend._generate_seq()
    return ros_backend.select_map(seq, selection.map_name)


@app.delete("/api/maps/{map_name}", response_model=Feedback, tags=["Maps"])
async def delete_map(map_name: str):
    """删除默认地图根目录下的地图文件夹"""
    seq = ros_backend._generate_seq()
    return ros_backend.delete_map(seq, map_name)


# ==================== 复合拓扑接口 ====================

@app.get("/api/composite-topologies", tags=["Composite Topology"])
async def list_composite_topologies():
    return ros_backend.list_composite_topologies()


@app.get("/api/composite-topologies/{name}", response_model=CompositeTopology, tags=["Composite Topology"])
async def get_composite_topology(name: str):
    try:
        return ros_backend.get_composite_topology(name)
    except FileNotFoundError as e:
        raise HTTPException(status_code=404, detail=str(e))
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/composite-topologies", response_model=Feedback, tags=["Composite Topology"])
async def create_composite_topology(request: CompositeTopologyCreate):
    return ros_backend.create_composite_topology(ros_backend._generate_seq(), request)


@app.delete("/api/composite-topologies/{name}", response_model=Feedback, tags=["Composite Topology"])
async def delete_composite_topology(name: str):
    return ros_backend.delete_composite_topology(ros_backend._generate_seq(), name)


@app.post("/api/composite-topologies/{name}/navigate", response_model=Feedback, tags=["Composite Topology"])
async def navigate_composite_topology(name: str, target: CompositeNavigationTarget):
    return ros_backend.start_composite_navigation(ros_backend._generate_seq(), name, target)


# ==================== 建图接口 ====================

@app.post("/api/mapping/start", response_model=Feedback, tags=["Mapping"])
async def start_mapping(config: MappingConfig = MappingConfig()):
    """
    开始 SLAM 建图 (Command: 3)

    参数:
    - pcdmap_index: 点云地图索引列表 (sequence<unsigned short>)
    """
    seq = ros_backend._generate_seq()
    return ros_backend.start_mapping(seq, config)


@app.post("/api/mapping/stop", response_model=Feedback, tags=["Mapping"])
async def stop_mapping():
    """停止建图并保存地图 (Command: 4)"""
    seq = ros_backend._generate_seq()
    return ros_backend.stop_mapping(seq)


# ==================== 重定位接口 ====================

@app.post("/api/reloc/start", response_model=Feedback, tags=["Relocalization"])
async def start_relocalization(config: RelocalizationConfig = RelocalizationConfig()):
    """
    开始重定位 (Command: 6)

    参数:
    - pcdmap_index: 点云地图索引列表 (sequence<unsigned short>)
    """
    seq = ros_backend._generate_seq()
    return ros_backend.start_relocalization(seq, config)


@app.post("/api/reloc/init", response_model=Feedback, tags=["Relocalization"])
async def init_relocalization(config: RelocalizationConfig):
    """
    重定位初始化 - 设置初始位姿 (Command: 7)

    参数:
    - pcdmap_index: 点云地图索引列表 (sequence<unsigned short>)
    - x, y, yaw: 初始位姿
    """
    seq = ros_backend._generate_seq()
    if config.x is None or config.y is None or config.yaw is None:
        raise HTTPException(status_code=400, detail="x, y, yaw are required for initialization")
    return ros_backend.init_relocalization(seq, config)


@app.get("/api/reloc/check", response_model=Feedback, tags=["Relocalization"])
async def check_relocalization():
    """检查重定位是否已经锁定"""
    seq = ros_backend._generate_seq()
    return ros_backend.check_relocalization(seq)


@app.post("/api/reloc/stop", response_model=Feedback, tags=["Relocalization"])
async def stop_relocalization():
    """停止 Web 启动的重定位节点"""
    seq = ros_backend._generate_seq()
    return ros_backend.stop_relocalization(seq)


# ==================== 导航接口 ====================

@app.post("/api/nav/start", response_model=Feedback, tags=["Navigation"])
async def start_navigation(config: Optional[NavigationConfig] = None):
    """开始导航 (Command: 8)"""
    seq = ros_backend._generate_seq()
    return ros_backend.start_navigation(seq, config)


@app.post("/api/nav/single", response_model=Feedback, tags=["Navigation"])
async def navigate_single_node(target: NavigationTarget):
    """单节点导航 (Command: 9)"""
    seq = ros_backend._generate_seq()
    return ros_backend.navigate_single_node(seq, target.node_name)


@app.post("/api/nav/multi-loop", response_model=Feedback, tags=["Navigation"])
async def navigate_multi_loop(targets: NavigationTargets):
    """多节点循环导航 (Command: 10)"""
    seq = ros_backend._generate_seq()
    return ros_backend.navigate_multi_loop(seq, targets.node_names)


@app.post("/api/nav/multi-once", response_model=Feedback, tags=["Navigation"])
async def navigate_multi_once(targets: NavigationTargets):
    """多节点单次导航 (Command: 11)"""
    seq = ros_backend._generate_seq()
    return ros_backend.navigate_multi_once(seq, targets.node_names)


@app.post("/api/nav/pause", response_model=Feedback, tags=["Navigation"])
async def pause_navigation():
    """暂停导航 (Command: 13)"""
    seq = ros_backend._generate_seq()
    return ros_backend.pause_navigation(seq)


@app.post("/api/nav/resume", response_model=Feedback, tags=["Navigation"])
async def resume_navigation():
    """恢复导航 (Command: 14)"""
    seq = ros_backend._generate_seq()
    return ros_backend.resume_navigation(seq)


@app.post("/api/nav/return", response_model=Feedback, tags=["Navigation"])
async def return_to_start():
    """返回起始节点 (Command: 15)"""
    seq = ros_backend._generate_seq()
    return ros_backend.return_to_start(seq)


@app.post("/api/nav/stop", response_model=Feedback, tags=["Navigation"])
async def stop_all():
    """停止所有功能 (Command: 99)"""
    seq = ros_backend._generate_seq()
    return ros_backend.stop_all(seq)


@app.post("/api/bridge/stop", response_model=Feedback, tags=["Bridge"])
async def stop_bridge_motion():
    """停止速度桥的 Unitree 速度输出，不取消导航或其他 ROS 节点。"""
    seq = ros_backend._generate_seq()
    return ros_backend.set_bridge_motion_enabled(seq, False)


@app.post("/api/bridge/run", response_model=Feedback, tags=["Bridge"])
async def run_bridge_motion():
    """恢复速度桥的 Unitree 速度输出。"""
    seq = ros_backend._generate_seq()
    return ros_backend.set_bridge_motion_enabled(seq, True)


@app.post("/api/nav/waypoints", response_model=Feedback, tags=["Navigation"])
async def upload_waypoints(file: UploadFile = File(...)):
    """
    上传 JSON 路点文件并导航

    JSON格式:
    {
        "waypoints": [
            {"name": "p1", "x": 1.0, "y": 2.0, "yaw": 0.0},
            ...
        ],
        "mode": "loop"
    }
    """
    try:
        content = await file.read()
        data = json.loads(content)
        waypoints_file = WaypointsFile(**data)

        # 先添加所有节点
        seq = ros_backend._generate_seq()
        for waypoint in waypoints_file.waypoints:
            ros_backend.add_node(ros_backend._generate_seq(), waypoint)

        # 然后开始导航
        node_names = [wp.name for wp in waypoints_file.waypoints]
        if waypoints_file.mode == "loop":
            return ros_backend.navigate_multi_loop(seq, node_names)
        else:
            return ros_backend.navigate_multi_once(seq, node_names)

    except json.JSONDecodeError:
        raise HTTPException(status_code=400, detail="Invalid JSON format")
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


# ==================== 拓扑管理接口 ====================

@app.post("/api/topo/node", response_model=Feedback, tags=["Topology"])
async def add_node(node: Node, map_name: Optional[str] = None):
    """添加拓扑节点"""
    seq = ros_backend._generate_seq()
    return ros_backend.add_node(seq, node, map_name)


@app.post("/api/topo/edge", response_model=Feedback, tags=["Topology"])
async def add_edge(edge: Edge, map_name: Optional[str] = None):
    """添加拓扑边"""
    seq = ros_backend._generate_seq()
    return ros_backend.add_edge(seq, edge, map_name)


@app.delete("/api/topo/{name}", response_model=Feedback, tags=["Topology"])
async def delete_item(name: str, map_name: Optional[str] = None):
    """删除节点或边 (Command: 1)"""
    seq = ros_backend._generate_seq()
    return ros_backend.delete_item(seq, name, map_name)


@app.get("/api/topo/query/{name}", tags=["Topology"])
async def query_item(name: str):
    """查询节点或边 (Command: 2)"""
    seq = ros_backend._generate_seq()
    return ros_backend.query_item(seq, name)


@app.get("/api/topo/nodes", response_model=List[Node], tags=["Topology"])
async def get_all_nodes():
    """获取所有节点"""
    return ros_backend.get_all_nodes()


@app.get("/api/topo/edges", response_model=List[Edge], tags=["Topology"])
async def get_all_edges():
    """获取所有边"""
    return ros_backend.get_all_edges()


@app.post("/api/topo/teach/start", response_model=Feedback, tags=["Topology Teach"])
async def start_topology_teach(target: TopologyTeachTarget):
    """发送拓扑示教候选终点，并发布直线参考路径"""
    seq = ros_backend._generate_seq()
    return ros_backend.start_topology_teach(seq, target)


@app.get("/api/topo/teach/status", response_model=Optional[TopologyTeachSession], tags=["Topology Teach"])
async def get_topology_teach_status():
    """获取当前拓扑示教会话"""
    return ros_backend.get_topology_teach_status()


@app.post("/api/topo/teach/confirm", response_model=Feedback, tags=["Topology Teach"])
async def confirm_topology_teach(confirm: TopologyTeachConfirm = TopologyTeachConfirm()):
    """到达候选终点后，用当前 map->body 位姿保存拓扑点"""
    seq = ros_backend._generate_seq()
    return ros_backend.confirm_topology_teach(seq, confirm)


@app.post("/api/topo/teach/cancel", response_model=Feedback, tags=["Topology Teach"])
async def cancel_topology_teach():
    """取消当前拓扑示教会话并发布零速度"""
    seq = ros_backend._generate_seq()
    return ros_backend.cancel_topology_teach(seq)


# ==================== 状态查询接口 ====================
@app.get("/api/profiles", tags=["Navigation"])
async def list_profiles():
    return ros_backend.list_navigation_profiles()

@app.get("/api/status", tags=["Status"])
async def get_status():
    """获取系统状态"""
    return ros_backend.get_status()


@app.get("/api/feedback", response_model=List[Feedback], tags=["Status"])
async def get_feedback_history(limit: int = 20):
    """获取反馈历史"""
    return ros_backend.get_feedback_history(limit)


# ==================== 实时位置接口 ====================

@app.get("/api/position/current", response_model=CurrentPosition, tags=["Position"])
async def get_current_position():
    """获取当前实时位置"""
    return ros_backend.get_current_position()


@app.post("/api/position/record-waypoint", response_model=Feedback, tags=["Position"])
async def record_waypoint(name: str, connect_from: Optional[str] = None, map_name: Optional[str] = None):
    """一键记录当前位置为航点"""
    seq = ros_backend._generate_seq()
    return ros_backend.record_waypoint(seq, name, connect_from, map_name)


# ==================== 拓扑地图文件操作 ====================

@app.get("/api/topo/map", response_model=TopologyMap, tags=["Topology"])
async def get_topology_map(map_name: Optional[str] = None):
    """获取指定地图绑定的完整拓扑地图"""
    try:
        return ros_backend.get_topology_map(map_name)
    except FileNotFoundError as e:
        raise HTTPException(status_code=404, detail=str(e))
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/topo/map/load", response_model=Feedback, tags=["Topology"])
async def load_topology_map(topo_map: TopologyMap):
    """加载拓扑地图"""
    seq = ros_backend._generate_seq()
    return ros_backend.load_topology_map(seq, topo_map)


@app.post("/api/topo/map/save", response_model=Feedback, tags=["Topology"])
async def save_topology_map(map_name: Optional[str] = None):
    """保存当前地图绑定的拓扑地图"""
    seq = ros_backend._generate_seq()
    return ros_backend.save_topology_map(seq, map_name)


@app.post("/api/topo/map/clear", response_model=Feedback, tags=["Topology"])
async def clear_topology_map(map_name: Optional[str] = None):
    """清空指定地图绑定的拓扑地图"""
    seq = ros_backend._generate_seq()
    return ros_backend.clear_topology_map(seq, map_name)


# ==================== 导航任务管理接口 ====================

@app.post("/api/task/create", response_model=Feedback, tags=["Task"])
async def create_task(task: NavigationTask):
    """创建导航任务"""
    return ros_backend.create_task(task)


@app.get("/api/task/list", response_model=List[NavigationTask], tags=["Task"])
async def get_all_tasks(map_name: Optional[str] = None):
    """获取所有导航任务"""
    return ros_backend.get_all_tasks(map_name)


@app.get("/api/task/{task_id}", response_model=NavigationTask, tags=["Task"])
async def get_task(task_id: str):
    """获取指定任务详情"""
    task = ros_backend.get_task(task_id)
    if task is None:
        raise HTTPException(status_code=404, detail=f"Task '{task_id}' not found")
    return task


@app.put("/api/task/{task_id}", response_model=Feedback, tags=["Task"])
async def update_task(task_id: str, task: NavigationTask):
    """更新导航任务"""
    return ros_backend.update_task(task_id, task)


@app.delete("/api/task/{task_id}", response_model=Feedback, tags=["Task"])
async def delete_task(task_id: str):
    """删除导航任务"""
    return ros_backend.delete_task(task_id)


@app.post("/api/task/{task_id}/execute", response_model=Feedback, tags=["Task"])
async def execute_task(task_id: str):
    """执行导航任务"""
    seq = ros_backend._generate_seq()
    return ros_backend.execute_task(seq, task_id)


# ==================== 真实 ROS 数据接口 ====================

@app.get("/api/ros/odom", tags=["ROS Realtime"])
async def get_odometry(navigation_visual_session_id: Optional[int] = None):
    """获取 FAST-LIO 真实 Odometry 里程计消息"""
    return ros_backend.get_odom_message(navigation_visual_session_id)


@app.get("/api/ros/trajectory", tags=["ROS Realtime"])
async def get_trajectory(navigation_visual_session_id: Optional[int] = None):
    """获取 FAST-LIO 真实 Path 轨迹"""
    return ros_backend.get_trajectory_message(navigation_visual_session_id)


@app.get("/api/ros/viz-cloud", tags=["ROS Realtime"])
async def get_viz_cloud(navigation_visual_session_id: Optional[int] = None):
    """获取 FAST-LIO 真实前端显示用降采样点云"""
    return ros_backend.get_viz_cloud_message(navigation_visual_session_id)


@app.post("/api/ros/load-pcd", tags=["ROS Realtime"])
async def load_pcd(pcd_path: str = "", max_points: int = 50000):
    """
    从磁盘加载 PCD 地图文件并返回点云数据。
    - pcd_path: PCD 文件完整路径
    - max_points: 最大返回点数（默认 50000，0 表示不限量）
    """
    if not pcd_path:
        from fastapi import HTTPException
        raise HTTPException(status_code=400, detail="pcd_path is required")
    from pathlib import Path
    path = Path(pcd_path).expanduser().resolve()
    if not path.exists():
        from fastapi import HTTPException
        raise HTTPException(status_code=404, detail=f"PCD file not found: {path}")
    try:
        return ros_backend.load_pcd_map(str(path), max_points=max_points)
    except Exception as e:
        from fastapi import HTTPException
        raise HTTPException(status_code=500, detail=f"Failed to load PCD: {str(e)}")


@app.get("/", tags=["Root"])
async def root():
    """API 根路径"""
    return {
        "message": "Unitree B2 SLAM Web API",
        "version": "1.0.0",
        "docs": "/docs",
        "status": "running"
    }


@app.get("/health", tags=["Health"])
async def health_check():
    """健康检查"""
    return {"status": "healthy", "backend": backend_name}


if __name__ == "__main__":
    import uvicorn
    uvicorn.run(app, host="0.0.0.0", port=8000)
