import re  # 用正则限制地图文件夹名，避免路径穿越。
import shutil  # 删除地图目录时使用 rmtree。
from dataclasses import dataclass  # 用 dataclass 表达 Web 配置。
from pathlib import Path  # 用 Path 统一处理地图目录路径。
from typing import Dict, List, Optional  # 标注 API 返回结构。


_SAFE_MAP_NAME = re.compile(r"^[A-Za-z0-9_.-]+$")  # 地图名只允许安全文件夹字符。


@dataclass
class SlamWebConfig:  # Web 控制台自己的地图和 launch 默认配置。
    project_root: Path  # unitree-b2-slam-web 项目根目录。
    map_root: Path  # 默认地图根目录。
    global_map_name: str = "pgo_global_map.pcd"  # PGO 全局 PCD 文件名。
    navigation_launch_file: str = "navigation_g1.launch.py"  # 默认统一导航 bringup launch 文件。
    map_basename: str = "pgo_global_map"  # PCD/YAML/PGM 共享的基础文件名。

    @property
    def global_yaml_name(self) -> str:  # 返回建图输出的 2D YAML 文件名。
        return f"{self.map_basename}.yaml"  # 和 PCD 基础名保持一致。

    @property
    def global_pgm_name(self) -> str:  # 返回 2D 栅格图文件名。
        return f"{self.map_basename}.pgm"  # 和 YAML 内引用保持同名约定。


def _strip_quotes(value: str) -> str:  # 去掉简单 YAML 值外层引号。
    return value.strip().strip("'\"")  # 支持 'value' 和 "value"。


def _read_simple_yaml(path: Path) -> Dict[str, str]:  # 读取只含顶层 key/value 的轻量配置。
    values: Dict[str, str] = {}  # 保存解析出的键值。
    if not path.exists():  # 配置文件不存在时使用默认值。
        return values  # 返回空配置。
    for raw_line in path.read_text(encoding="utf-8").splitlines():  # 按行读取配置。
        line = raw_line.split("#", 1)[0].strip()  # 去掉注释和空白。
        if not line or ":" not in line:  # 跳过空行和非键值行。
            continue  # 继续下一行。
        key, raw_value = line.split(":", 1)  # 分割 key/value。
        values[key.strip()] = _strip_quotes(raw_value)  # 保存清理后的值。
    return values  # 返回配置字典。


def _resolve_under_project(project_root: Path, raw_path: str) -> Path:  # 解析配置里的路径。
    path = Path(raw_path).expanduser()  # 支持用户目录写法。
    if path.is_absolute():  # 绝对路径直接规整。
        return path.resolve()  # 返回绝对路径。
    return (project_root / path).resolve()  # 相对路径按项目根解释。


def load_slam_web_config(project_root: Path) -> SlamWebConfig:  # 从配置文件加载 Web 默认配置。
    project_root = Path(project_root).resolve()  # 规整项目根。
    config_path = project_root / "backend" / "config" / "slam_web.yaml"  # 默认配置文件位置。
    raw = _read_simple_yaml(config_path)  # 读取轻量 YAML。
    map_root = _resolve_under_project(project_root, raw.get("map_root", "maps"))  # 默认使用项目内 maps。
    map_basename = raw.get("map_basename", "pgo_global_map") or "pgo_global_map"  # 默认基础名。
    global_map_name = raw.get("global_map_name", f"{map_basename}.pcd") or f"{map_basename}.pcd"  # 默认 PCD 名。
    return SlamWebConfig(  # 返回规整后的配置对象。
        project_root=project_root,  # 保存项目根。
        map_root=map_root,  # 保存地图根。
        global_map_name=global_map_name,  # 保存全局 PCD 文件名。
        navigation_launch_file=raw.get("navigation_launch_file", "navigation_g1.launch.py") or "navigation_g1.launch.py",  # 保存导航 launch。
        map_basename=map_basename,  # 保存基础名。
    )


class MapCatalog:  # 管理 Web 可见的地图文件夹。
    def __init__(  # 构造地图目录管理器。
        self,  # 当前实例。
        project_root: Path,  # unitree-b2-slam-web 项目根。
        map_root: Optional[Path] = None,  # 可选地图根；测试可以注入。
        global_map_name: str = "pgo_global_map.pcd",  # PCD 文件名。
        map_basename: str = "pgo_global_map",  # PCD/YAML/PGM 基础名。
        navigation_launch_file: str = "navigation_g1.launch.py",  # 默认统一导航 bringup launch。
    ) -> None:
        self.project_root = Path(project_root).resolve()  # 保存项目根。
        self.map_root = Path(map_root or (self.project_root / "maps")).expanduser().resolve()  # 保存地图根。
        self.global_map_name = global_map_name  # 保存 PCD 文件名。
        self.map_basename = map_basename  # 保存基础名。
        self.navigation_launch_file = navigation_launch_file  # 保存导航 launch 文件名。

    @classmethod
    def from_project_root(cls, project_root: Path) -> "MapCatalog":  # 按项目配置构造目录管理器。
        config = load_slam_web_config(project_root)  # 读取默认配置。
        return cls(  # 转成目录管理器。
            project_root=config.project_root,  # 传入项目根。
            map_root=config.map_root,  # 传入地图根。
            global_map_name=config.global_map_name,  # 传入 PCD 名。
            map_basename=config.map_basename,  # 传入基础名。
            navigation_launch_file=config.navigation_launch_file,  # 传入导航 launch。
        )

    def config_message(self) -> Dict[str, object]:  # 返回前端可显示的默认配置。
        return {  # 组织 JSON 响应。
            "project_root": str(self.project_root),  # 项目根路径。
            "map_root": str(self.map_root),  # 默认地图根目录。
            "global_map_name": self.global_map_name,  # 统一 PCD 文件名。
            "global_yaml_name": f"{self.map_basename}.yaml",  # 统一 YAML 文件名。
            "global_pgm_name": f"{self.map_basename}.pgm",  # 统一 PGM 文件名。
            "map_basename": self.map_basename,  # 文件基础名。
            "navigation_launch_file": self.navigation_launch_file,  # 导航 launch。
        }

    def list_maps(self) -> List[Dict[str, object]]:  # 扫描默认地图根目录。
        self.map_root.mkdir(parents=True, exist_ok=True)  # 确保默认地图根存在。
        entries = []  # 保存有效地图。
        for child in sorted(self.map_root.iterdir(), key=lambda p: p.name):  # 稳定按名称排序。
            if not child.is_dir() or child.is_symlink():  # 只接受真实目录。
                continue  # 跳过非目录。
            try:  # 单个目录异常不影响整体列表。
                info = self.get_map(child.name)  # 读取地图详情。
            except (FileNotFoundError, ValueError):  # 缺少 PCD 或非法名时跳过。
                continue  # 继续扫描下一个目录。
            entries.append(info)  # 加入结果。
        return entries  # 返回地图列表。

    def get_map(self, name: str) -> Dict[str, object]:  # 返回单个地图详情。
        safe_name = self._validate_map_name(name)  # 校验地图名。
        map_dir = self._map_dir(safe_name)  # 解析地图目录。
        if not map_dir.is_dir():  # 地图目录不存在。
            raise FileNotFoundError(f"Map folder not found: {safe_name}")  # 抛出清晰错误。
        pcd_path = map_dir / self.global_map_name  # 全局 PCD 路径。
        if not pcd_path.exists():  # 缺少 PCD 不算可用地图。
            raise FileNotFoundError(f"Map PCD not found: {pcd_path}")  # 抛出清晰错误。
        yaml_path = map_dir / f"{self.map_basename}.yaml"  # 建图输出的 2D YAML 路径。
        pgm_path = map_dir / f"{self.map_basename}.pgm"  # 2D PGM 路径。
        topology_path = map_dir / "topology.json"  # Web 拓扑和任务绑定文件。
        patches_dir = map_dir / "patches"  # 关键帧 patch 目录。
        return {  # 组织前端地图条目。
            "name": safe_name,  # 地图文件夹名。
            "dir": str(map_dir),  # 地图目录绝对路径。
            "pcd_path": str(pcd_path),  # 全局 PCD 绝对路径。
            "yaml_path": str(yaml_path) if yaml_path.exists() else None,  # YAML 路径。
            "pgm_path": str(pgm_path) if pgm_path.exists() else None,  # PGM 路径。
            "topology_path": str(topology_path) if topology_path.exists() else None,  # 拓扑路径。
            "has_pcd": pcd_path.exists(),  # 是否有 3D PCD。
            "has_yaml": yaml_path.exists(),  # 是否有 2D YAML。
            "has_pgm": pgm_path.exists(),  # 是否有 PGM。
            "has_topology": topology_path.exists(),  # 是否有拓扑任务文件。
            "has_patches": patches_dir.is_dir(),  # 是否有 patches。
            "patch_count": self._count_patch_files(patches_dir),  # patch 数量。
            "size_bytes": self._dir_size(map_dir),  # 地图目录大小。
            "modified_at": map_dir.stat().st_mtime,  # 目录修改时间戳。
        }

    def resolve_pcd_path(self, name: str) -> Path:  # 根据地图名得到 PCD 路径。
        return Path(str(self.get_map(name)["pcd_path"]))  # 复用 get_map 的校验和存在性检查。

    def delete_map(self, name: str) -> Dict[str, object]:  # 删除默认地图根下的地图目录。
        safe_name = self._validate_map_name(name)  # 校验地图名。
        map_dir = self._map_dir(safe_name)  # 解析地图目录。
        self._assert_inside_root(map_dir)  # 确保不会删到地图根外。
        if not map_dir.exists():  # 不存在时返回清晰错误。
            raise FileNotFoundError(f"Map folder not found: {safe_name}")  # 抛出不存在。
        if not map_dir.is_dir() or map_dir.is_symlink():  # 只允许删除真实目录。
            raise ValueError(f"Map target is not a normal folder: {safe_name}")  # 拒绝危险目标。
        info = self.get_map(safe_name)  # 删除前读取信息，返回给前端反馈。
        shutil.rmtree(map_dir)  # 删除整个地图目录。
        return info  # 返回被删除地图信息。

    def _map_dir(self, name: str) -> Path:  # 解析地图目录绝对路径。
        return (self.map_root / name).resolve()  # 地图名只作为 map_root 下一级目录。

    def _validate_map_name(self, name: str) -> str:  # 校验地图名。
        candidate = str(name).strip()  # 清理空白。
        if not candidate or not _SAFE_MAP_NAME.fullmatch(candidate):  # 拒绝空名和危险字符。
            raise ValueError("map name can only contain letters, numbers, underscore, dash and dot")  # 抛错。
        return candidate  # 返回安全地图名。

    def _assert_inside_root(self, path: Path) -> None:  # 防止路径越界。
        root = self.map_root.resolve()  # 规整地图根。
        target = path.resolve()  # 规整目标路径。
        if target == root:  # 不能删除地图根本身。
            raise ValueError("refusing to operate on map root")  # 抛出安全错误。
        try:  # Python 3.10 支持 relative_to。
            target.relative_to(root)  # 验证目标在 root 内。
        except ValueError as exc:  # 不在 root 内。
            raise ValueError("map path escapes map root") from exc  # 抛出安全错误。

    def _dir_size(self, path: Path) -> int:  # 计算目录大小。
        total = 0  # 累加字节数。
        for item in path.rglob("*"):  # 遍历目录下所有文件。
            if item.is_file():  # 只统计普通文件。
                total += item.stat().st_size  # 累加文件大小。
        return total  # 返回总字节数。

    def _count_patch_files(self, path: Path) -> int:  # 统计 patches 里的 PCD 数量。
        if not path.is_dir():  # 没有 patches 目录。
            return 0  # 返回 0。
        return sum(1 for item in path.iterdir() if item.is_file() and item.suffix == ".pcd")  # 统计 PCD 文件。
