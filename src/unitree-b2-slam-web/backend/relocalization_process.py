import os  # 需要 os.getpgid 定位 ros2 launch 进程组。
import re  # 需要正则限制 launch 参数文件名。
import shlex  # 需要 shlex.quote 安全拼接 bash source 命令。
import signal  # 需要 SIGINT/SIGTERM 关闭 ROS2 launch。
import subprocess  # 需要 Popen 启动 ros2 launch。
import time  # 需要时间戳命名日志文件。
from dataclasses import dataclass  # 使用 dataclass 表达配置和状态。
from pathlib import Path  # 使用 Path 统一处理路径。
from typing import Callable, List, Optional, TextIO  # 标注可注入依赖和状态字段。


_SAFE_LAUNCH_FILE = re.compile(r"^[A-Za-z0-9_.-]+$")  # 只允许简单文件名，不允许路径分隔符。


def _bool_arg(value: bool) -> str:  # 把 Python bool 转成 ROS launch 参数字符串。
    return "true" if value else "false"  # ROS2 launch 使用 true/false 文本。


def _validate_launch_file(name: str) -> str:  # 校验来自前端的配置文件名。
    if not _SAFE_LAUNCH_FILE.fullmatch(name):  # 拒绝包含 /、空格、引号等危险字符的输入。
        raise ValueError(f"Invalid launch config file name: {name}")  # 抛出清晰错误给上层。
    return name  # 返回原始安全文件名。


@dataclass
class RelocalizationLaunchConfig:  # 表示一次重定位 launch 的可调选项。
    map_path: str  # localizer 要加载的 PCD 地图完整路径。
    use_localizer_rviz: bool = False  # 是否打开本机 RViz；机器狗部署默认关闭。
    use_sim_time: bool = False  # 是否使用仿真时间。
    robot_profile: str = "g1"  # 终端和 Web 共用的 localizer/runtime_profiles 配置名。

    def normalized(self) -> "RelocalizationLaunchConfig":  # 返回校验后的安全配置。
        return RelocalizationLaunchConfig(  # 构造新对象，避免修改调用方实例。
            map_path=str(self.map_path),  # 规整为字符串，供 Path 和 launch 参数使用。
            use_localizer_rviz=bool(self.use_localizer_rviz),  # 规整布尔值。
            use_sim_time=bool(self.use_sim_time),  # 规整布尔值。
            robot_profile=_validate_launch_file(self.robot_profile),  # 校验共用运行 Profile 名称。
        )

    def map_prefix(self) -> str:  # localizer_launch.py 的 map 参数需要不带 .pcd 的前缀。
        path = Path(self.map_path)  # 转为 Path 便于处理后缀。
        if path.suffix == ".pcd":  # 如果传入的是完整 PCD 文件。
            return str(path.with_suffix(""))  # 去掉 .pcd 后缀。
        return str(path)  # 否则按前缀直接传给 launch。


@dataclass
class RelocalizationProcessState:  # 表示当前重定位 launch 运行状态。
    pid: int  # ros2 launch 父进程 pid。
    command: List[str]  # 传给 Popen 的命令数组。
    log_path: str  # stdout/stderr 合并后的日志路径。
    started_at: float  # 启动时间戳。
    config: RelocalizationLaunchConfig  # 本次启动使用的重定位配置。


@dataclass
class RelocalizationStopResult:  # 表示停止重定位 launch 的结果。
    was_running: bool  # 停止前是否存在运行中的 launch。
    pid: Optional[int]  # 被停止的 launch pid，不存在时为 None。
    log_path: Optional[str]  # 对应日志路径，不存在时为 None。


class RelocalizationProcessManager:  # 管理 Web 触发的 localizer_launch.py 进程。
    def __init__(  # 允许测试注入 Popen/killpg/getpgid。
        self,  # 当前管理器实例。
        source_root: Path,  # ROS 工作空间 src 目录。
        workspace_setup: Path,  # install/setup.bash 路径。
        ros_setup: Path,  # /opt/ros/<distro>/setup.bash 路径。
        log_dir: Path,  # 重定位日志输出目录。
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
        self._process: Optional[subprocess.Popen] = None  # 当前重定位进程句柄。
        self._log_handle: Optional[TextIO] = None  # 当前日志文件句柄。
        self._state: Optional[RelocalizationProcessState] = None  # 当前运行状态。

    def start(self, config: RelocalizationLaunchConfig) -> RelocalizationProcessState:  # 启动重定位 launch。
        config = config.normalized()  # 先校验并规整参数。
        self._clear_if_exited()  # 清理已退出的旧进程状态。
        if self._process is not None and self._process.poll() is None:  # 如果已有运行中的 launch。
            raise RuntimeError("Relocalization launch is already running")  # 拒绝重复启动。
        self.log_dir.mkdir(parents=True, exist_ok=True)  # 确保日志目录存在。
        log_path = self.log_dir / f"relocalization_{int(time.time())}.log"  # 生成本次日志路径。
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
        self._state = RelocalizationProcessState(  # 保存运行状态给上层反馈。
            pid=process.pid,  # 记录 pid。
            command=command,  # 记录命令。
            log_path=str(log_path),  # 记录日志路径。
            started_at=time.time(),  # 记录启动时间。
            config=config,  # 记录启动配置。
        )
        return self._state  # 返回运行状态。

    def stop(self, timeout_sec: float = 8.0) -> RelocalizationStopResult:  # 停止重定位 launch。
        self._clear_if_exited()  # 先清理已退出的进程。
        if self._process is None or self._state is None:  # 如果没有运行中的 launch。
            return RelocalizationStopResult(False, None, None)  # 返回无进程可停。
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
        return RelocalizationStopResult(True, state.pid, state.log_path)  # 返回停止结果。

    def current_state(self) -> Optional[RelocalizationProcessState]:  # 查询当前重定位 launch 状态。
        self._clear_if_exited()  # 查询前清理已退出进程。
        return self._state  # 返回状态或 None。

    def _build_command(self, config: RelocalizationLaunchConfig) -> List[str]:  # 生成 Popen 命令数组。
        launch_args = [  # 只允许固定白名单 launch 参数。
            "ros2",  # ROS2 CLI。
            "launch",  # ROS2 launch 子命令。
            "localizer",  # 重定位包名。
            "localizer_launch.py",  # 重定位 launch 文件名。
            f"use_localizer_rviz:={_bool_arg(config.use_localizer_rviz)}",  # 控制是否打开本机 RViz。
            f"use_sim_time:={_bool_arg(config.use_sim_time)}",  # 实机默认关闭 sim time；回放 rosbag 时再传 true。
            f"robot_profile:={config.robot_profile}",  # 终端和 Web 使用同一个 Profile 选择算法 YAML。
            f"map:={config.map_prefix()}",  # 传递不带 .pcd 后缀的地图前缀。
        ]
        shell_text = "set -e; "  # 任一 source/launch 失败时让 bash 退出。
        shell_text += f"source {shlex.quote(str(self.ros_setup))}; "  # 加载 ROS 环境。
        shell_text += f"source {shlex.quote(str(self.workspace_setup))}; "  # 加载工作空间环境。
        shell_text += "exec " + " ".join(shlex.quote(arg) for arg in launch_args)  # 用 ros2 launch 替换 bash。
        return ["bash", "-lc", shell_text]  # 返回无 shell=True 的 Popen 参数。

    def _clear_if_exited(self) -> None:  # 清理已经自然退出的重定位进程。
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
