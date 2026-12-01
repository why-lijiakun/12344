import os  # 需要 os.getpgid 定位 ros2 launch 进程组。
import re  # 需要正则限制 launch 文件名。
import shlex  # 需要 shlex.quote 安全拼接 bash 命令。
import signal  # 需要 SIGINT/SIGTERM 关闭 ROS2 launch。
import subprocess  # 需要 Popen 启动 ros2 launch。
import time  # 需要时间戳命名日志文件。
from dataclasses import dataclass  # 使用 dataclass 表达配置和状态。
from pathlib import Path  # 使用 Path 统一处理路径。
from typing import Callable, List, Optional, TextIO  # 标注可注入依赖和状态字段。


_SAFE_LAUNCH_FILE = re.compile(r"^[A-Za-z0-9_.-]+$")  # 只允许简单 launch/config 文件名。


def _bool_arg(value: bool) -> str:  # 把 Python bool 转成 ROS launch 参数字符串。
    return "true" if value else "false"  # ROS2 launch 使用 true/false 文本。


def _validate_simple_file(name: str) -> str:  # 校验来自前端的简单文件名。
    if not _SAFE_LAUNCH_FILE.fullmatch(name):  # 拒绝路径分隔符、空格和 shell 特殊字符。
        raise ValueError(f"Invalid launch/config file name: {name}")  # 抛出清晰错误。
    return name  # 返回安全文件名。


@dataclass
class NavigationLaunchConfig:  # 表示一次拓扑导航 launch 的可调选项。
    map_path: str  # 选中地图的 PCD 完整路径；供上层记录和 localizer 使用。
    launch_file: str = "navigation_g1.launch.py"  # unitree_navigation_bringup 包里的 profile launch 文件。
    map_basename: str = "pgo_global_map"  # 传给 bringup/localizer 的地图 basename。
    start_localizer: bool = True  # managed 模式由 bringup 同一 launch 启动 localizer。
    start_g1_bridge: bool = True  # 是否启动 Unitree 速度桥；实机导航需为 true，否则 /cmd_vel 不下发到运动 SDK。
    start_scan_clear: bool = True  # 兼容字段；自定义拓扑导航第一版不启动 scan_clear。
    nav2_autostart: bool = False  # 兼容字段；自定义拓扑导航不使用 Nav2 生命周期。
    use_rviz: bool = False  # 兼容字段；自定义拓扑导航 launch 不启动 RViz。
    use_sim_time: bool = False  # 是否使用仿真时间；实机默认关闭。
    nav2_params_file: str = ""  # 兼容旧前端字段；不再传给导航 launch。
    topo_nav_params_file: str = ""  # 可选 unitree_topo_nav 参数文件；空值使用 launch 默认。
    topology_file: str = ""  # 当前地图绑定的 topology.json；传给 unitree_topo_nav。
    safety_profile: str = "test"  # bringup safety profile；production 未标定时 launch 会 fail-fast。

    def normalized(self) -> "NavigationLaunchConfig":  # 返回校验后的安全配置。
        return NavigationLaunchConfig(  # 构造新对象，避免修改调用方实例。
            map_path=str(self.map_path),  # 规整地图路径字符串。
            launch_file=_validate_simple_file(self.launch_file),  # 校验 bringup launch 文件。
            map_basename=_validate_simple_file(self.map_basename or "pgo_global_map"),  # 校验地图 basename。
            start_localizer=bool(self.start_localizer),  # 规整布尔值。
            start_g1_bridge=bool(self.start_g1_bridge),  # 规整布尔值。
            start_scan_clear=bool(self.start_scan_clear),  # 规整布尔值。
            nav2_autostart=bool(self.nav2_autostart),  # 规整布尔值。
            use_rviz=bool(self.use_rviz),  # 规整布尔值。
            use_sim_time=bool(self.use_sim_time),  # 规整布尔值。
            nav2_params_file=str(self.nav2_params_file or ""),  # 旧字段保留但不传给自定义导航。
            topo_nav_params_file=str(self.topo_nav_params_file or ""),  # 允许绝对路径参数文件，靠 shlex 防注入。
            topology_file=str(self.topology_file or ""),  # 允许绝对路径 topology.json，靠 shlex 防注入。
            safety_profile=_validate_simple_file(self.safety_profile or "test"),  # 校验 profile 名。
        )

    def map_prefix(self) -> str:  # 兼容旧测试/调用；自定义拓扑导航 launch 不再使用 map 参数。
        path = Path(self.map_path)  # 转为 Path 便于处理后缀。
        if path.suffix in (".pcd", ".yaml", ".pgm"):  # 如果传入具体地图文件。
            return str(path.with_suffix(""))  # 去掉后缀作为 map 前缀。
        return str(path)  # 否则按前缀直接传给 launch。

    def map_dir(self) -> str:  # bringup 使用地图目录传给 localizer/topo nav。
        path = Path(self.map_path)  # 转为 Path 便于处理后缀。
        if path.suffix in (".pcd", ".yaml", ".pgm"):  # 如果传入具体地图文件。
            return str(path.parent)  # 使用所在目录。
        return str(path)  # 否则认为调用方已传地图目录。


@dataclass
class NavigationProcessState:  # 表示当前导航 launch 运行状态。
    pid: int  # ros2 launch 父进程 pid。
    command: List[str]  # 传给 Popen 的命令数组。
    log_path: str  # stdout/stderr 合并后的日志路径。
    started_at: float  # 启动时间戳。
    config: NavigationLaunchConfig  # 本次启动使用的导航配置。


@dataclass
class NavigationStopResult:  # 表示停止导航 launch 的结果。
    was_running: bool  # 停止前是否存在运行中的 launch。
    pid: Optional[int]  # 被停止的 launch pid，不存在时为 None。
    log_path: Optional[str]  # 对应日志路径，不存在时为 None。


class NavigationProcessManager:  # 管理 Web 触发的自定义拓扑导航 launch 进程。
    def __init__(  # 允许测试注入 Popen/killpg/getpgid。
        self,  # 当前管理器实例。
        source_root: Path,  # ROS 工作空间 src 目录。
        workspace_setup: Path,  # install/setup.bash 路径。
        ros_setup: Path,  # /opt/ros/<distro>/setup.bash 路径。
        log_dir: Path,  # 导航日志输出目录。
        popen_factory: Callable = subprocess.Popen,  # 默认使用真实 subprocess.Popen。
        getpgid: Callable[[int], int] = os.getpgid,  # 默认使用系统 os.getpgid。
        killpg: Callable[[int, int], None] = os.killpg,  # 默认使用系统 os.killpg。
    ) -> None:
        self.source_root = Path(source_root)  # 保存源码根路径。
        self.workspace_setup = Path(workspace_setup)  # 保存工作空间 setup 路径。
        self.ros_setup = Path(ros_setup)  # 保存 ROS setup 路径。
        self.log_dir = Path(log_dir)  # 保存日志目录路径。
        self.popen_factory = popen_factory  # 保存 Popen 工厂，便于测试替换。
        self.getpgid = getpgid  # 保存进程组查询函数。
        self.killpg = killpg  # 保存进程组发信号函数。
        self._process: Optional[subprocess.Popen] = None  # 当前导航 launch 进程句柄。
        self._log_handle: Optional[TextIO] = None  # 当前日志文件句柄。
        self._state: Optional[NavigationProcessState] = None  # 当前运行状态。

    def start(self, config: NavigationLaunchConfig) -> NavigationProcessState:  # 启动导航 launch。
        config = config.normalized()  # 先校验并规整参数。
        self._clear_if_exited()  # 清理已退出的旧进程状态。
        if self._process is not None and self._process.poll() is None:  # 如果已有运行中的 launch。
            raise RuntimeError("Navigation launch is already running")  # 拒绝重复启动。
        self.log_dir.mkdir(parents=True, exist_ok=True)  # 确保日志目录存在。
        log_path = self.log_dir / f"navigation_{int(time.time())}.log"  # 生成本次日志路径。
        log_handle = log_path.open("a", encoding="utf-8")  # 打开日志文件供子进程写入。
        command = self._build_command(config)  # 生成固定白名单 launch 命令。
        process = self.popen_factory(  # 启动 ros2 launch。
            command,  # bash -lc 命令数组。
            stdout=log_handle,  # 标准输出写日志。
            stderr=subprocess.STDOUT,  # 标准错误合并到同一日志。
            cwd=str(self.source_root),  # 以源码根作为工作目录。
            start_new_session=True,  # 创建独立进程组，停止时整体关闭。
        )
        self._process = process  # 保存进程句柄。
        self._log_handle = log_handle  # 保存日志句柄。
        self._state = NavigationProcessState(  # 保存运行状态给上层反馈。
            pid=process.pid,  # 记录 pid。
            command=command,  # 记录命令。
            log_path=str(log_path),  # 记录日志路径。
            started_at=time.time(),  # 记录启动时间。
            config=config,  # 记录启动配置。
        )
        return self._state  # 返回运行状态。

    def stop(self, timeout_sec: float = 8.0) -> NavigationStopResult:  # 停止导航 launch。
        self._clear_if_exited()  # 先清理已退出的进程。
        if self._process is None or self._state is None:  # 如果没有运行中的 launch。
            return NavigationStopResult(False, None, None)  # 返回无进程可停。
        process = self._process  # 保存当前进程引用。
        state = self._state  # 保存当前状态引用。
        try:  # 优先温和关闭。
            pgid = self.getpgid(process.pid)  # 获取 launch 进程组 id。
            self.killpg(pgid, signal.SIGINT)  # 向整个进程组发 SIGINT。
            process.wait(timeout=timeout_sec)  # 等待 ROS2 节点清理退出。
        except subprocess.TimeoutExpired:  # 如果 SIGINT 后仍未退出。
            pgid = self.getpgid(process.pid)  # 重新获取进程组 id。
            self.killpg(pgid, signal.SIGTERM)  # 再发 SIGTERM。
            process.wait(timeout=3.0)  # 再等待短时间。
        finally:  # 无论停止结果如何都清理状态。
            self._close_log_handle()  # 关闭父进程日志句柄。
            self._process = None  # 清空进程句柄。
            self._state = None  # 清空运行状态。
        return NavigationStopResult(True, state.pid, state.log_path)  # 返回停止结果。

    def current_state(self) -> Optional[NavigationProcessState]:  # 查询当前导航 launch 状态。
        self._clear_if_exited()  # 查询前清理已退出进程。
        return self._state  # 返回状态或 None。

    def _build_command(self, config: NavigationLaunchConfig) -> List[str]:  # 生成 Popen 命令数组。
        launch_args = [  # 只允许固定白名单 launch 参数。
            "ros2",  # ROS2 CLI。
            "launch",  # ROS2 launch 子命令。
            "unitree_navigation_bringup",  # 统一导航 bringup 包。
            config.launch_file,  # 默认 navigation_g1.launch.py。
            f"map_dir:={config.map_dir()}",  # 地图目录，供 localizer 和 topology 推导使用。
            f"map_basename:={config.map_basename}",  # 地图 basename。
            f"use_sim_time:={_bool_arg(config.use_sim_time)}",  # 实机默认关闭 sim time；回放 rosbag 时再传 true。
            f"start_localizer:={_bool_arg(config.start_localizer)}",  # managed/external localizer 语义。
            "start_topo_nav:=true",  # Web 启动导航时始终包含 topo nav。
            f"start_safety_supervisor:=true",  # 始终启动 Task 12 supervisor，门控 /cmd_vel_nav 为最终 /cmd_vel。
            "start_local_planner:=false",  # future local planner 不在本任务启动。
            f"start_bridge:={_bool_arg(config.start_g1_bridge)}",  # bringup 统一桥接参数，实机默认 true。
            f"safety_profile:={config.safety_profile}",  # test/dry_run/production。
        ]
        if config.topology_file:  # 如果已选择地图拓扑文件。
            launch_args.append(f"topology_file:={config.topology_file}")  # 传递给 unitree_topo_nav。
        if config.topo_nav_params_file:  # 如果前端显式指定拓扑导航参数文件。
            launch_args.append(f"topo_nav_params_file:={config.topo_nav_params_file}")  # 通过 bringup 覆盖 topo params。
        shell_text = "set -e; "  # 任一 source/launch 失败时让 bash 退出。
        shell_text += f"source {shlex.quote(str(self.ros_setup))}; "  # 加载 ROS 环境。
        shell_text += f"source {shlex.quote(str(self.workspace_setup))}; "  # 加载工作空间环境。
        shell_text += "exec " + " ".join(shlex.quote(arg) for arg in launch_args)  # 用 ros2 launch 替换 bash。
        return ["bash", "-lc", shell_text]  # 返回无 shell=True 的 Popen 参数。

    def _clear_if_exited(self) -> None:  # 清理已经自然退出的导航进程。
        if self._process is None:  # 没有进程时无需处理。
            return  # 直接返回。
        if self._process.poll() is None:  # 进程仍在运行。
            return  # 保留当前状态。
        self._close_log_handle()  # 进程已退出，关闭日志句柄。
        self._process = None  # 清空进程句柄。
        self._state = None  # 清空运行状态。

    def _close_log_handle(self) -> None:  # 关闭父进程侧日志句柄。
        if self._log_handle is None:  # 没有日志句柄时无需处理。
            return  # 直接返回。
        self._log_handle.close()  # 关闭日志文件。
        self._log_handle = None  # 清空句柄引用。
