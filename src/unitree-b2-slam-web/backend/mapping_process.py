import os  # 需要 os.getpgid 来定位 ros2 launch 的进程组。
import re  # 需要正则限制 launch 参数文件名，避免前端输入变成任意 shell。
import shlex  # 需要 shlex.quote 安全拼接 bash source 命令。
import signal  # 需要 SIGINT/SIGTERM 模拟 Ctrl+C 停止 ROS2 launch。
import subprocess  # 需要 Popen 启动 ros2 launch 并保存进程句柄。
import time  # 需要时间戳命名日志文件。
from dataclasses import dataclass, field  # 使用 dataclass 表达配置和运行状态。
from pathlib import Path  # 使用 Path 统一处理工作空间、配置和日志路径。
from typing import Callable, Dict, List, Optional, TextIO  # 标注可注入依赖和返回结构。


_SAFE_LAUNCH_FILE = re.compile(r"^[A-Za-z0-9_.-]+$")  # 只允许简单文件名，不允许路径分隔符。


def _bool_arg(value: bool) -> str:  # 把 Python bool 转成 ROS launch 常用字符串。
    return "true" if value else "false"  # ROS2 launch 参数使用 true/false 文本。


def _validate_launch_file(name: str) -> str:  # 校验来自 API 的 launch 配置文件名。
    if not _SAFE_LAUNCH_FILE.fullmatch(name):  # 拒绝包含 /、空格、引号等危险字符的输入。
        raise ValueError(f"Invalid launch config file name: {name}")  # 抛出清晰错误给上层反馈。
    return name  # 返回原始文件名，供命令生成使用。


@dataclass
class MappingLaunchConfig:  # 表示一次建图 launch 的可调选项。
    pcdmap_index: List[int] = field(default_factory=list)  # 保留 Unitree 协议里的点云地图索引。
    map_name: str = ""  # 前端传入的地图名称；用于展示和推导保存目录。
    robot_profile: str = "g1"  # 从 profile 推导 FAST-LIO/PGO 配置文件名。
    save_dir: str = ""  # 本次建图停止时传给 /pgo/save_maps 的地图输出目录。
    save_patches: bool = True  # 是否保存关键帧 patch 和 poses.txt。
    use_lio: bool = True  # 是否由 PGO launch 同时启动 FAST-LIO。
    rviz: bool = False  # 是否打开本机 RViz；机器狗部署默认关闭，实时显示交给前端。
    lio_config_file: str = ""  # FAST-LIO 配置文件名。
    pgo_config_file: str = ""  # PGO 配置文件名。

    def normalized(self) -> "MappingLaunchConfig":  # 返回校验后的安全配置。
        return MappingLaunchConfig(  # 构造一份新对象，避免修改调用方对象。
            pcdmap_index=list(self.pcdmap_index),  # 复制索引列表，避免外部后续修改影响状态。
            map_name=str(self.map_name),  # 规整为字符串，便于反馈展示。
            save_dir=str(self.save_dir),  # 规整为字符串，便于后续 Path 处理。
            save_patches=bool(self.save_patches),  # 规整布尔值。
            use_lio=bool(self.use_lio),  # 规整布尔值。
            rviz=bool(self.rviz),  # 规整布尔值。
            robot_profile=_validate_launch_file(self.robot_profile),
            lio_config_file=_validate_launch_file(self.lio_config_file or f"fastlio_{self.robot_profile}.yaml"),
            pgo_config_file=_validate_launch_file(self.pgo_config_file or f"pgo_{self.robot_profile}.yaml"),
        )

@dataclass
class MappingProcessState:  # 表示当前建图进程运行状态。
    pid: int  # ros2 launch 父进程 pid。
    command: List[str]  # 传给 Popen 的命令数组。
    log_path: str  # stdout/stderr 合并后的日志路径。
    started_at: float  # 启动时间戳。
    config: MappingLaunchConfig  # 本次启动使用的建图配置。
    viz: Dict[str, float]  # FAST-LIO 可视化降采样参数。
    global_map_name: str  # PGO 保存的全局 PCD 文件名。


@dataclass
class MappingStopResult:  # 表示停止建图的结果。
    was_running: bool  # 停止前是否存在运行中的建图进程。
    pid: Optional[int]  # 被停止的进程 pid，不存在时为 None。
    log_path: Optional[str]  # 对应日志文件路径，不存在时为 None。


class MappingProcessManager:  # 管理 Web 触发的建图 ros2 launch 进程。
    def __init__(  # 允许测试注入 Popen/killpg/getpgid。
        self,  # 当前管理器实例。
        source_root: Path,  # ROS 工作空间 src 目录，用于读取源码 YAML。
        workspace_setup: Path,  # install/setup.bash 路径。
        ros_setup: Path,  # /opt/ros/<distro>/setup.bash 路径。
        log_dir: Path,  # 建图日志输出目录。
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
        self._process: Optional[subprocess.Popen] = None  # 当前建图进程句柄。
        self._log_handle: Optional[TextIO] = None  # 当前日志文件句柄。
        self._state: Optional[MappingProcessState] = None  # 当前建图运行状态。

    def start(self, config: MappingLaunchConfig) -> MappingProcessState:  # 启动建图进程。
        config = config.normalized()  # 先校验并规整 API 参数。
        self._clear_if_exited()  # 清理已退出的旧进程状态。
        if self._process is not None and self._process.poll() is None:  # 如果已有运行中的建图进程。
            raise RuntimeError("Mapping launch is already running")  # 拒绝重复启动，避免多套 SLAM 抢 topic。
        self.log_dir.mkdir(parents=True, exist_ok=True)  # 确保日志目录存在。
        log_path = self.log_dir / f"mapping_{int(time.time())}.log"  # 生成本次建图日志路径。
        log_handle = log_path.open("a", encoding="utf-8")  # 打开日志文件供子进程写入。
        command = self._build_command(config)  # 生成固定白名单 launch 命令。
        process = self.popen_factory(  # 启动 ros2 launch。
            command,  # bash -lc 命令数组。
            stdout=log_handle,  # 标准输出写日志。
            stderr=subprocess.STDOUT,  # 标准错误合并进同一个日志。
            cwd=str(self.source_root),  # 以源码根作为工作目录，便于相对路径排查。
            start_new_session=True,  # 创建独立进程组，停止时可以整体 Ctrl+C。
        )
        self._process = process  # 保存进程句柄。
        self._log_handle = log_handle  # 保存日志句柄，停止时关闭。
        self._state = MappingProcessState(  # 保存运行状态给上层反馈。
            pid=process.pid,  # 记录进程 pid。
            command=command,  # 记录 Popen 命令。
            log_path=str(log_path),  # 记录日志路径。
            started_at=time.time(),  # 记录启动时间。
            config=config,  # 记录启动配置。
            viz=self._read_visual_config(config.lio_config_file),  # 读取 FAST-LIO viz 降采样参数。
            global_map_name=self._read_global_map_name(config.pgo_config_file),  # 读取 PGO 全局地图文件名。
        )
        return self._state  # 返回运行状态。

    def stop(self, timeout_sec: float = 8.0) -> MappingStopResult:  # 停止建图进程。
        self._clear_if_exited()  # 先清理已退出的进程。
        if self._process is None or self._state is None:  # 如果没有运行中的建图进程。
            return MappingStopResult(False, None, None)  # 返回无进程可停。
        process = self._process  # 保存当前进程引用。
        state = self._state  # 保存当前状态引用。
        try:  # 优先走温和关闭。
            pgid = self.getpgid(process.pid)  # 获取 ros2 launch 进程组 id。
            self.killpg(pgid, signal.SIGINT)  # 向整个进程组发 SIGINT，相当于 Ctrl+C。
            process.wait(timeout=timeout_sec)  # 等待 ROS2 节点清理退出。
        except subprocess.TimeoutExpired:  # 如果 SIGINT 后仍未退出。
            pgid = self.getpgid(process.pid)  # 重新获取进程组 id。
            self.killpg(pgid, signal.SIGTERM)  # 再发 SIGTERM 强制结束。
            process.wait(timeout=3.0)  # 再等待短时间。
        finally:  # 无论停止结果如何都清理管理器状态。
            self._close_log_handle()  # 关闭父进程持有的日志句柄。
            self._process = None  # 清空进程句柄。
            self._state = None  # 清空运行状态。
        return MappingStopResult(True, state.pid, state.log_path)  # 返回停止结果。

    def current_state(self) -> Optional[MappingProcessState]:  # 查询当前建图进程状态。
        self._clear_if_exited()  # 查询前清理已退出进程。
        return self._state  # 返回状态或 None。

    def _build_command(self, config: MappingLaunchConfig) -> List[str]:  # 生成 Popen 命令数组。
        launch_args = [  # 只允许固定白名单 launch 参数。
            "ros2",  # ROS2 CLI。
            "launch",  # ROS2 launch 子命令。
            "pgo",  # 建图后端包名。
            f"pgo_{config.robot_profile}.launch.py",  # G1建图 launch 文件名。
            f"use_lio:={_bool_arg(config.use_lio)}",  # 控制是否同时启动 FAST-LIO。
            f"rviz:={_bool_arg(config.rviz)}",  # 控制是否打开 RViz 实时显示。
            f"lio_config_file:={config.lio_config_file}",  # 传递 FAST-LIO 配置文件。
            f"pgo_config_file:={config.pgo_config_file}",  # 传递 PGO 配置文件。
        ]
        shell_text = "set -e; "  # 任一 source/launch 失败时让 bash 退出。
        shell_text += f"source {shlex.quote(str(self.ros_setup))}; "  # 加载 ROS 环境。
        shell_text += f"source {shlex.quote(str(self.workspace_setup))}; "  # 加载工作空间环境。
        shell_text += "exec " + " ".join(shlex.quote(arg) for arg in launch_args)  # 用 ros2 launch 替换 bash。
        return ["bash", "-lc", shell_text]  # 返回无 shell=True 的 Popen 参数。

    def _read_visual_config(self, lio_config_file: str) -> Dict[str, float]:  # 读取 FAST-LIO 显示降采样参数。
        defaults = {  # 默认值与 fastlio2/src/lio_node.cpp 中的节点默认保持一致。
            "visual_publish_period": 0.2,  # 默认可视化发布周期秒数。
            "visual_cloud_resolution": 0.3,  # 默认可视化体素分辨率米数。
        }
        config_path = self.source_root / "fastlio2" / "config" / lio_config_file  # 拼出源码 YAML 路径。
        if not config_path.exists():  # 如果源码配置不存在。
            return defaults  # 返回默认值，不阻断建图启动。
        values = dict(defaults)  # 复制默认值作为结果基线。
        for raw_line in config_path.read_text(encoding="utf-8").splitlines():  # 逐行读取简单 YAML。
            line = raw_line.split("#", 1)[0].strip()  # 去掉行内注释并裁剪空白。
            if ":" not in line:  # 跳过空行或非键值行。
                continue  # 继续下一行。
            key, raw_value = line.split(":", 1)  # 分割顶层 key/value。
            key = key.strip()  # 清理 key 空白。
            raw_value = raw_value.strip()  # 清理 value 空白。
            if key in values and raw_value:  # 只读取当前关心的两个数值键。
                values[key] = float(raw_value)  # 转成浮点数返回给前端显示。
        return values  # 返回可视化降采样配置。

    def _read_global_map_name(self, pgo_config_file: str) -> str:  # 读取 PGO 保存的全局地图文件名。
        default_name = "pgo_global_map.pcd"  # 当前 pgo/config/pgo_g1.yaml 使用的默认全局 PCD 文件名。
        config_path = self.source_root / "pgo" / "config" / pgo_config_file  # 拼出 PGO YAML 路径。
        if not config_path.exists():  # 如果源码配置不存在。
            return default_name  # 返回项目约定默认值。
        for raw_line in config_path.read_text(encoding="utf-8").splitlines():  # 逐行读取简单 YAML。
            line = raw_line.split("#", 1)[0].strip()  # 去掉行内注释并裁剪空白。
            if ":" not in line:  # 跳过空行或非键值行。
                continue  # 继续下一行。
            key, raw_value = line.split(":", 1)  # 分割顶层 key/value。
            if key.strip() != "global_map_name":  # 只关心全局地图文件名。
                continue  # 继续下一行。
            value = raw_value.strip().strip("'\"")  # 去掉 YAML 中常见的引号。
            return value or default_name  # 空值时回退默认值。
        return default_name  # 未配置时回退默认值。

    def _clear_if_exited(self) -> None:  # 清理已经自然退出的建图进程。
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
