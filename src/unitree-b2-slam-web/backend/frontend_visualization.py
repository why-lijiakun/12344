import threading  # 用锁保护 ROS 回调线程和 FastAPI 请求线程之间共享的数据。
import struct  # 用于解析 PCD 二进制数据。
import math  # 用于过滤 PointCloud2 中的 NaN/Inf 点。
import time  # 记录 ROS 数据抵达 Web 后端的单调时间，用于诊断实时流是否停更。
from typing import Dict, List, Optional, Tuple  # 标注缓存结构，保持接口清晰。

try:  # ROS Python 消息模块在部分 venv 中需要 numpy。
    from nav_msgs.msg import Odometry, Path as RosPath  # 订阅 FAST-LIO 里程计和轨迹。
    from rclpy.time import Time as RosTime  # TF 查询使用最新可用变换。
    from sensor_msgs.msg import PointCloud2  # 订阅 FAST-LIO 的前端显示点云。
except ModuleNotFoundError as exc:  # 允许纯 PCD 单元测试在无 numpy venv 中运行。
    if exc.name != "numpy":  # 非 numpy 缺失说明 ROS 环境本身有问题。
        raise  # 继续暴露真实导入错误。
    Odometry = object  # type: ignore[assignment]  # PCD 测试不实例化 ROS bridge。
    RosPath = object  # type: ignore[assignment]  # PCD 测试不订阅 Path。
    RosTime = None  # type: ignore[assignment]  # PCD 测试不查询 TF。
    PointCloud2 = object  # type: ignore[assignment]  # PCD 测试不订阅 PointCloud2。


def _stamp_to_float(stamp) -> float:  # 把 ROS builtin_interfaces/Time 转成前端可读时间戳。
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9  # 秒和纳秒合成为浮点秒。


def _header_to_dict(header) -> Dict[str, object]:  # 转换 ROS header 为前端已有类型结构。
    return {  # 返回和前端 ROSHeader 兼容的字段。
        "seq": 0,  # ROS2 Header 没有 seq，这里保持字段兼容。
        "stamp": _stamp_to_float(header.stamp),  # 使用 ROS 消息时间戳。
        "frame_id": header.frame_id,  # 保留消息坐标系。
    }


def _orientation_to_dict(orientation) -> Dict[str, float]:  # 转换四元数为 JSON dict。
    return {  # 保持 geometry_msgs/Quaternion 字段名。
        "x": float(orientation.x),  # 四元数 x。
        "y": float(orientation.y),  # 四元数 y。
        "z": float(orientation.z),  # 四元数 z。
        "w": float(orientation.w),  # 四元数 w。
    }


def _position_to_dict(position) -> Dict[str, float]:  # 转换三维坐标为 JSON dict。
    return {  # 保持 geometry_msgs/Point 字段名。
        "x": float(position.x),  # X 坐标。
        "y": float(position.y),  # Y 坐标。
        "z": float(position.z),  # Z 坐标。
    }


def _normalize_frame(frame_id: str, fallback: str) -> str:  # 清理 frame_id，避免空字符串破坏 TF 查询。
    cleaned = (frame_id or fallback or "").strip()
    if cleaned.startswith("/"):  # ROS2 frame_id 通常不带前导斜杠。
        cleaned = cleaned[1:]
    return cleaned or fallback


def _rotation_matrix_from_quaternion(rotation) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]:
    x = float(rotation.x)
    y = float(rotation.y)
    z = float(rotation.z)
    w = float(rotation.w)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    x /= norm
    y /= norm
    z /= norm
    w /= norm
    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z
    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


def _apply_transform(points: List[Dict[str, float]], transform) -> List[Dict[str, float]]:  # 把点批量变换到目标 frame。
    matrix = _rotation_matrix_from_quaternion(transform.rotation)
    tx = float(transform.translation.x)
    ty = float(transform.translation.y)
    tz = float(transform.translation.z)
    transformed = []
    for point in points:
        x = float(point["x"])
        y = float(point["y"])
        z = float(point["z"])
        transformed.append(
            {
                "x": matrix[0][0] * x + matrix[0][1] * y + matrix[0][2] * z + tx,
                "y": matrix[1][0] * x + matrix[1][1] * y + matrix[1][2] * z + ty,
                "z": matrix[2][0] * x + matrix[2][1] * y + matrix[2][2] * z + tz,
            }
        )
    return transformed


# ======================== PCD 文件加载 ========================


_POINT_FIELD_FORMATS = {  # sensor_msgs/PointField datatype 到 struct 格式的映射。
    1: "b",  # INT8。
    2: "B",  # UINT8。
    3: "h",  # INT16。
    4: "H",  # UINT16。
    5: "i",  # INT32。
    6: "I",  # UINT32。
    7: "f",  # FLOAT32。
    8: "d",  # FLOAT64。
}


def _pointcloud2_field_unpacker(msg: PointCloud2, field_name: str):  # 为 PointCloud2 字段生成 unpack 函数。
    fields = {field.name: field for field in msg.fields}  # 按字段名索引 ROS 字段描述。
    field = fields.get(field_name)  # 找到 x/y/z 字段。
    if field is None:  # 缺少字段时无法解析。
        raise ValueError(f"PointCloud2 missing field: {field_name}")  # 抛出清晰错误。
    fmt = _POINT_FIELD_FORMATS.get(int(field.datatype))  # 获取 struct 格式。
    if fmt is None:  # 不支持的 datatype。
        raise ValueError(f"Unsupported PointCloud2 datatype for {field_name}: {field.datatype}")  # 抛出清晰错误。
    prefix = ">" if msg.is_bigendian else "<"  # 按消息大小端选择 struct 前缀。
    unpacker = struct.Struct(prefix + fmt)  # 构造可复用 unpacker。
    return field.offset, unpacker  # 返回字段偏移和 unpacker。


def _read_pointcloud2_xyz(msg: PointCloud2) -> List[Dict[str, float]]:  # 不依赖 numpy/sensor_msgs_py 解析 PointCloud2。
    x_offset, x_unpacker = _pointcloud2_field_unpacker(msg, "x")  # 获取 x 字段解析器。
    y_offset, y_unpacker = _pointcloud2_field_unpacker(msg, "y")  # 获取 y 字段解析器。
    z_offset, z_unpacker = _pointcloud2_field_unpacker(msg, "z")  # 获取 z 字段解析器。
    data = bytes(msg.data)  # 转成 bytes，兼容 array/bytes 类型。
    points = []  # 保存解析后的点。
    for row in range(int(msg.height)):  # 遍历每一行。
        row_base = row * int(msg.row_step)  # 计算当前行起始偏移。
        for col in range(int(msg.width)):  # 遍历每一列。
            base = row_base + col * int(msg.point_step)  # 计算当前点起始偏移。
            try:  # 防止异常长度消息导致后端崩溃。
                x = float(x_unpacker.unpack_from(data, base + x_offset)[0])  # 解析 x。
                y = float(y_unpacker.unpack_from(data, base + y_offset)[0])  # 解析 y。
                z = float(z_unpacker.unpack_from(data, base + z_offset)[0])  # 解析 z。
            except struct.error:  # 数据长度不足。
                continue  # 跳过损坏点。
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):  # 跳过 NaN/Inf。
                continue  # 保持前端点云干净。
            points.append({"x": x, "y": y, "z": z})  # 保存点。
    return points  # 返回所有有效点。


def _pcd_split_header_and_data(raw: bytes) -> Tuple[List[str], bytes]:  # 从 PCD 原始字节分离 header/data。
    header_lines: List[str] = []  # 保存 header 行。
    offset = 0  # 当前读取偏移。
    while offset < len(raw):  # 逐行扫描 header。
        next_newline = raw.find(b"\n", offset)  # 找下一行结尾。
        if next_newline == -1:  # 没有 DATA 行。
            raise ValueError("Invalid PCD file: no DATA line found")  # 抛出格式错误。
        line_bytes = raw[offset : next_newline + 1]  # 包含换行的当前行。
        offset = next_newline + 1  # 移到下一行。
        line_text = line_bytes.decode("ascii", errors="replace")  # header 按 ASCII 解码。
        header_lines.append(line_text)  # 保存 header 行。
        if line_text.strip().upper().startswith("DATA "):  # DATA 行标记 header 结束。
            return header_lines, raw[offset:]  # 返回 header 和剩余点数据。
    raise ValueError("Invalid PCD file: no DATA line found")  # 防御性错误。


def _pcd_parse_header(header_lines: List[str]) -> Tuple[Dict[str, object], str]:
    """解析 PCD 文件头，返回字段信息和数据模式。"""
    h = {
        "fields": [],
        "sizes": [],
        "types": [],
        "counts": [],
        "points": 0,
        "width": 0,
        "height": 0,
    }
    data_mode = "binary"
    for raw_line in header_lines:
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if not parts:
            continue
        key = parts[0]
        if key == "FIELDS":
            h["fields"] = parts[1:]
        elif key == "SIZE":
            h["sizes"] = [int(s) for s in parts[1:]]
        elif key == "TYPE":
            h["types"] = list(parts[1:])
        elif key == "COUNT":
            h["counts"] = [int(c) for c in parts[1:]]
        elif key == "POINTS":
            h["points"] = int(parts[1])
        elif key == "WIDTH":
            h["width"] = int(parts[1])
        elif key == "HEIGHT":
            h["height"] = int(parts[1])
        elif key == "DATA":
            data_mode = parts[1]
    return h, data_mode


def _pcd_binary_fmt(types: List[str], sizes: List[int], counts: List[int]) -> str:
    """根据 PCD 类型、大小和 count 生成 struct unpack 格式字符串。"""
    fmt = "<"  # PCD binary 默认小端。
    for t, s, c in zip(types, sizes, counts):  # 遍历每个字段的类型定义。
        if t == "F" and s == 4:  # 32 位浮点。
            char = "f"  # struct float。
        elif t == "F" and s == 8:  # 64 位浮点。
            char = "d"  # struct double。
        elif t == "U" and s == 1:  # 8 位无符号整数。
            char = "B"  # struct uint8。
        elif t == "U" and s == 2:  # 16 位无符号整数。
            char = "H"  # struct uint16。
        elif t == "U" and s == 4:  # 32 位无符号整数。
            char = "I"  # struct uint32。
        elif t == "I" and s == 1:  # 8 位有符号整数。
            char = "b"  # struct int8。
        elif t == "I" and s == 2:  # 16 位有符号整数。
            char = "h"  # struct int16。
        elif t == "I" and s == 4:  # 32 位有符号整数。
            char = "i"  # struct int32。
        else:  # 其他组合暂不支持。
            raise ValueError(f"Unsupported PCD field type/size: {t}{s}")  # 抛出清晰错误。
        fmt += char * c  # count>1 的字段展开为多个值。
    return fmt  # 返回完整 struct 格式。


def _uniform_sample_indices(total_points: int, max_points: int) -> Tuple[List[int], str]:
    if total_points <= 0:  # 空点云无需采样。
        return [], "none"  # 返回空索引。
    if max_points <= 0 or total_points <= max_points:  # 没有上限或未达到上限。
        return list(range(total_points)), "none"  # 全量返回。
    if max_points == 1:  # 只允许返回一个点时保留文件开头。
        return [0], "uniform_index"  # 避免除以 0。

    span = total_points - 1  # 让最后一个采样点覆盖文件末尾。
    slots = max_points - 1  # 采样槽数量。
    indices = [int(round(i * span / slots)) for i in range(max_points)]  # 按文件顺序均匀抽样。
    return indices, "uniform_index"  # 返回有序索引。


def load_pcd_file(pcd_path: str, max_points: int = 0) -> Dict[str, object]:
    """
    从磁盘加载 PCD 文件，返回与 VizCloud 兼容的点云结构。
    使用标准库解析 binary/ascii 格式，避免部署环境额外依赖 numpy。
    max_points=0 表示不限量（返回全部点数）。
    """
    with open(pcd_path, "rb") as f:  # 以二进制读取，兼容 binary PCD。
        raw = f.read()  # 读取完整文件。
    header_lines, data_bytes = _pcd_split_header_and_data(raw)  # 分离 header 和点数据。
    h, data_mode = _pcd_parse_header(header_lines)  # 解析 header。
    fields = list(h["fields"])  # 字段名列表。
    sizes = list(h["sizes"])  # 字段字节大小列表。
    types = list(h["types"])  # 字段类型列表。
    counts = list(h["counts"]) or [1] * len(fields)  # COUNT 缺省时按 1 处理。
    if not (fields and sizes and types and counts):  # 必要字段缺失。
        raise ValueError("Invalid PCD header: FIELDS/SIZE/TYPE/COUNT missing")  # 抛出格式错误。
    if not (len(fields) == len(sizes) == len(types) == len(counts)):  # 字段描述长度必须一致。
        raise ValueError("Invalid PCD header: field metadata length mismatch")  # 抛出格式错误。
    num_points = int(h["points"] or (h["width"] * h["height"]))  # POINTS 缺省时用 width*height。
    selected_indices, downsample_method = _uniform_sample_indices(num_points, max_points)  # 根据总点数决定是否抽样。
    value_indices: Dict[str, int] = {}  # xyz 字段在展开值里的索引。
    value_index = 0  # 当前展开值索引。
    for field, count in zip(fields, counts):  # 遍历字段，处理 COUNT>1。
        field_lower = field.lower()  # 字段名大小写无关。
        if field_lower in ("x", "y", "z"):  # 记录 xyz 起始索引。
            value_indices[field_lower] = value_index  # 保存索引。
        value_index += int(count)  # 移到下一个字段。
    if not all(axis in value_indices for axis in ("x", "y", "z")):  # 必须有 xyz。
        raise ValueError(f"PCD missing x/y/z fields: {fields}")  # 抛出格式错误。

    points = []  # 保存返回给前端的点。
    if data_mode == "binary":  # 处理 binary PCD。
        point_bytes_per = sum(int(s) * int(c) for s, c in zip(sizes, counts))  # 每点字节数。
        unpacker = struct.Struct(_pcd_binary_fmt(types, sizes, counts))  # 生成二进制 unpacker。
        for i in selected_indices:  # 按抽样索引跳读，避免只取文件开头。
            offset = i * point_bytes_per  # 计算当前点偏移。
            if offset + unpacker.size > len(data_bytes):  # 数据不足时停止。
                break  # 退出循环。
            values = unpacker.unpack_from(data_bytes, offset)  # 解包当前点。
            x = float(values[value_indices["x"]])  # 取 x。
            y = float(values[value_indices["y"]])  # 取 y。
            z = float(values[value_indices["z"]])  # 取 z。
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):  # 跳过 NaN/Inf。
                points.append({"x": x, "y": y, "z": z})  # 保存点。
    elif data_mode == "ascii":  # 处理 ascii PCD。
        text = data_bytes.decode("ascii", errors="replace")  # 点数据按 ASCII 解码。
        selected_set = set(selected_indices)  # ASCII 只能顺序扫描，用集合判断当前行是否需要解析。
        last_selected = selected_indices[-1] if selected_indices else -1  # 最后一个需要读取的点序号。
        for point_index, raw_line in enumerate(text.splitlines()):  # 遍历每一行点。
            if point_index > last_selected:  # 已越过最后一个抽样点。
                break  # 停止扫描。
            if point_index not in selected_set:  # 当前点不在抽样比例内。
                continue  # 跳过解析，减少 CPU。
            parts = raw_line.strip().split()  # 拆分字段值。
            if len(parts) <= max(value_indices.values()):  # 字段数量不足。
                continue  # 跳过损坏行。
            try:  # 防止单行数值格式异常。
                x = float(parts[value_indices["x"]])  # 解析 x。
                y = float(parts[value_indices["y"]])  # 解析 y。
                z = float(parts[value_indices["z"]])  # 解析 z。
            except ValueError:  # 非数值行。
                continue  # 跳过。
            if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):  # 跳过 NaN/Inf。
                points.append({"x": x, "y": y, "z": z})  # 保存点。
    else:  # 其他模式暂不支持。
        raise ValueError(f"Unsupported PCD data mode: {data_mode}")  # 例如 binary_compressed。

    return {  # 返回与前端 VizCloud 兼容的结构。
        "header": {"seq": 0, "stamp": 0.0, "frame_id": "map"},  # 静态地图固定 map frame。
        "topic": pcd_path,  # 用路径标识数据来源。
        "points": points,  # 返回点列表。
        "count": len(points),  # 实际返回点数。
        "max_points": max_points if max_points > 0 else len(points),  # 返回上限。
        "raw_count": num_points,  # PCD 原始点数，便于前端展示采样比例。
        "downsample_method": downsample_method,  # none 或 uniform_index。
    }


# ======================== ROS 可视化桥 ========================


class FrontendVisualizationBridge:  # ROS2 topic 到前端 HTTP 轮询数据的轻量桥。
    def __init__(
        self,
        node,
        max_cloud_points: int = 0,
        tf_buffer=None,
        display_frame: str = "map",
        fallback_display_frame: str = "odom",
        body_frame: str = "body",
    ) -> None:  # 传入已在 executor 中 spin 的 rclpy node。
        self.node = node  # 保存 ROS2 节点引用。
        self.max_cloud_points = max_cloud_points or 1_000_000  # 无硬限制，前端自行管理累积。
        self.tf_buffer = tf_buffer  # 后端持有完整 TF 树，浏览器端不再做坐标变换。
        self.display_frame = _normalize_frame(display_frame, "map")  # 优先把可视化数据转到 map。
        self.fallback_display_frame = _normalize_frame(fallback_display_frame, "odom")  # 建图无 map TF 时退到 odom。
        self.body_frame = _normalize_frame(body_frame, "body")  # 机器人本体系。
        self._lock = threading.Lock()  # 回调线程和请求线程共享缓存，需要加锁。
        self._latest_odom: Optional[Odometry] = None  # 缓存最新 FAST-LIO 里程计。
        self._latest_odom_payload: Optional[Dict[str, object]] = None  # 缓存已转换的机器人位姿。
        self._trajectory_payload = self._empty_trajectory("odom")  # 缓存最新轨迹点。
        self._latest_world_cloud = self._empty_viz_cloud("/fastlio2/viz_world_cloud", "odom")  # 缓存已转换世界系显示点云。
        self._latest_body_cloud = self._empty_viz_cloud("/fastlio2/viz_body_cloud", "body")  # 缓存已转换 body 当前帧显示点云。
        self._navigation_visual_session_id = 0  # 单调递增的导航实时可视化会话编号。
        self._active_navigation_visual_session_id: Optional[int] = None  # 当前业务导航会话；None 表示没有活动会话。
        self._navigation_visual_baseline = {}  # 会话开始时各数据流的最新时间戳，旧数据不能泄漏进新任务。
        self._odom_sub = node.create_subscription(  # 订阅 FAST-LIO 里程计。
            Odometry,  # 消息类型。
            "/fastlio2/lio_odom",  # 话题名来自 fastlio2/src/lio_node.cpp。
            self._odom_callback,  # 收到消息后更新缓存。
            20,  # 队列深度。
        )
        self._path_sub = node.create_subscription(  # 订阅 FAST-LIO 路径。
            RosPath,  # 消息类型。
            "/fastlio2/lio_path",  # 话题名来自 fastlio2/src/lio_node.cpp。
            self._path_callback,  # 收到消息后更新轨迹缓存。
            5,  # 队列深度。
        )
        self._viz_world_cloud_sub = node.create_subscription(  # 订阅 FAST-LIO 内部降采样过的世界系显示点云。
            PointCloud2,  # 消息类型。
            "/fastlio2/viz_world_cloud",  # 前端显示优先用世界系 viz 点云。
            self._viz_world_cloud_callback,  # 收到消息后抽取有限点数给浏览器。
            2,  # 队列深度小一些，保证前端看到新数据。
        )
        self._viz_body_cloud_sub = node.create_subscription(  # 订阅 FAST-LIO 内部降采样过的 body 当前帧点云。
            PointCloud2,  # 消息类型。
            "/fastlio2/viz_body_cloud",  # body 当前帧点云，前端会按 odom 位姿变换到世界中显示。
            self._viz_body_cloud_callback,  # 收到消息后抽取有限点数给浏览器。
            2,  # 队列深度小一些，保证前端看到新数据。
        )

    def begin_navigation_visual_session(self) -> int:
        """开始一次业务导航的专属实时可视化会话，屏蔽此前缓存的数据。"""
        with self._lock:
            self._navigation_visual_session_id += 1
            session_id = self._navigation_visual_session_id
            self._active_navigation_visual_session_id = session_id
            self._navigation_visual_baseline = {
                "odom": self._payload_stamp(self._latest_odom_payload),
                "trajectory": self._latest_trajectory_stamp(),
                "world": self._payload_stamp(self._latest_world_cloud),
                "body": self._payload_stamp(self._latest_body_cloud),
            }
        return session_id

    def end_navigation_visual_session(self, session_id: Optional[int] = None) -> None:
        """结束当前导航会话；对已结束会话的读取统一返回空实时层。"""
        with self._lock:
            if session_id is not None and session_id != self._active_navigation_visual_session_id:
                return
            self._active_navigation_visual_session_id = None
            self._navigation_visual_baseline = {}

    def navigation_visual_session_status(self) -> Dict[str, object]:
        """返回导航页用来隔离实时层的会话状态。"""
        with self._lock:
            return {
                "id": self._navigation_visual_session_id,
                "active": self._active_navigation_visual_session_id is not None,
                "active_id": self._active_navigation_visual_session_id,
            }

    def visualization_health(self) -> Dict[str, object]:
        """返回实时流健康度，区分未收到点云、空点云与 TF 转换失败。"""
        with self._lock:
            return {
                "world": self._cloud_health_locked(self._latest_world_cloud),
                "body": self._cloud_health_locked(self._latest_body_cloud),
                "trajectory": {
                    "received": "_received_at_monotonic" in self._trajectory_payload,
                    "stamp": self._latest_trajectory_stamp(),
                    "point_count": int(self._trajectory_payload.get("count", 0)),
                    "source_frame": self._trajectory_payload.get("source_frame"),
                    "display_frame": self._trajectory_payload.get("display_frame"),
                    "transform_error": self._trajectory_payload.get("transform_error"),
                },
                "odom": {
                    "received": bool(self._latest_odom_payload),
                    "stamp": self._payload_stamp(self._latest_odom_payload),
                    "source_frame": (
                        self._latest_odom_payload.get("source_frame")
                        if self._latest_odom_payload else None
                    ),
                    "display_frame": (
                        self._latest_odom_payload.get("display_frame")
                        if self._latest_odom_payload else None
                    ),
                    "transform_error": (
                        self._latest_odom_payload.get("transform_error")
                        if self._latest_odom_payload else None
                    ),
                },
            }

    def get_odom_message(self, navigation_visual_session_id: Optional[int] = None) -> Dict[str, object]:  # 返回前端 Odometry 结构。
        with self._lock:  # 读取共享缓存时加锁。
            odom_payload = dict(self._latest_odom_payload) if self._latest_odom_payload else None  # 拿到已转换位姿。
            if not self._session_allows_payload_locked(
                navigation_visual_session_id,
                "odom",
                odom_payload,
            ):
                odom_payload = None
        if odom_payload is None:  # 如果真实 ROS 数据尚未到达。
            return self._empty_odom_message()  # 返回空位姿，前端不崩溃。
        odom_payload.pop("_received_at_monotonic", None)
        return odom_payload

    def get_trajectory_message(self, navigation_visual_session_id: Optional[int] = None) -> Dict[str, object]:  # 返回前端轨迹结构。
        with self._lock:  # 读取共享缓存时加锁。
            trajectory = dict(self._trajectory_payload)  # 复制轨迹点，避免请求过程中被回调修改。
            trajectory["points"] = list(self._trajectory_payload.get("points", []))
            point_stamps = list(self._trajectory_payload.get("_point_stamps", []))
            if navigation_visual_session_id is not None:
                if not self._session_is_active_locked(navigation_visual_session_id):
                    return self._empty_trajectory(self.fallback_display_frame)
                baseline = self._navigation_visual_baseline.get("trajectory")
                if baseline is not None:
                    kept = [
                        (point, stamp)
                        for point, stamp in zip(trajectory["points"], point_stamps)
                        if stamp > baseline
                    ]
                    trajectory["points"] = [point for point, _stamp in kept]
                    trajectory["count"] = len(trajectory["points"])
            trajectory.pop("_point_stamps", None)
            trajectory.pop("_received_at_monotonic", None)
        return trajectory  # 返回前端 Trajectory 类型。

    def get_viz_cloud_message(self, navigation_visual_session_id: Optional[int] = None) -> Dict[str, object]:  # 返回前端显示点云结构。
        with self._lock:  # 读取共享缓存时加锁。
            world = dict(self._latest_world_cloud)  # 复制世界系点云缓存。
            body = dict(self._latest_body_cloud)  # 复制 body 当前帧点云缓存。
            if not self._session_allows_payload_locked(
                navigation_visual_session_id,
                "world",
                world,
            ):
                world = self._empty_viz_cloud("/fastlio2/viz_world_cloud", self.fallback_display_frame)
            if not self._session_allows_payload_locked(
                navigation_visual_session_id,
                "body",
                body,
            ):
                body = self._empty_viz_cloud("/fastlio2/viz_body_cloud", self.body_frame)
            world.pop("_received_at_monotonic", None)
            body.pop("_received_at_monotonic", None)
        # 只返回最新一帧，历史帧由前端按时间戳和体素累积，避免每次轮询重复传输历史点云。
        return {  # 返回新结构，同时保留旧字段兼容。
            "world": world,  # 世界系最新帧点云，前端暗色累积显示。
            "body": body,  # 当前帧 body 点云，前端亮色显示。
            "header": world["header"],  # 兼容旧前端字段。
            "topic": world["topic"],  # 兼容旧前端字段。
            "points": world["points"],  # 兼容旧前端字段。
            "count": world["count"],  # 兼容旧前端字段。
            "max_points": world["max_points"],  # 兼容旧前端字段。
        }

    def load_pcd_map(self, pcd_path: str, max_points: int = 50000) -> Dict[str, object]:  # 从磁盘加载 PCD 文件。
        """加载磁盘上的 PCD 文件，返回与 VizCloud 兼容的点云结构。"""
        return load_pcd_file(pcd_path, max_points=max_points)

    def _odom_callback(self, msg: Odometry) -> None:  # FAST-LIO 里程计回调。
        payload = self._odom_to_dict(msg)  # 优先用 TF 转成显示坐标系。
        payload["_received_at_monotonic"] = time.monotonic()
        with self._lock:  # 写共享缓存时加锁。
            self._latest_odom = msg  # 保存最新里程计。
            self._latest_odom_payload = payload  # 保存已转换后的前端数据。

    def _path_callback(self, msg: RosPath) -> None:  # FAST-LIO 路径回调。
        raw_points = [  # 提取前端 3D 视图需要的轨迹点。
            {
                "x": float(pose.pose.position.x),  # 轨迹点 X。
                "y": float(pose.pose.position.y),  # 轨迹点 Y。
                "z": float(pose.pose.position.z),  # 轨迹点 Z。
            }
            for pose in msg.poses[-2000:]  # 最多保留最近 2000 个点，避免前端绘制负担过大。
        ]
        point_stamps = [_stamp_to_float(pose.header.stamp) for pose in msg.poses[-2000:]]
        source_frame = _normalize_frame(msg.header.frame_id, self.fallback_display_frame)
        points, frame_id, transform_applied, transform_error = self._transform_points_for_display(raw_points, source_frame)
        with self._lock:  # 写共享缓存时加锁。
            self._trajectory_payload = {  # 替换轨迹缓存。
                "points": points,
                "count": len(points),
                "source_frame": source_frame,
                "display_frame": frame_id,
                "frame_id": frame_id,
                "transform_applied": transform_applied,
                "transform_error": transform_error,
                "map_coordinate_ready": (
                    frame_id == self.display_frame
                    and transform_error is None
                    and (transform_applied or source_frame == self.display_frame)
                ),
                "_point_stamps": point_stamps,
                "_received_at_monotonic": time.monotonic(),
            }

    def _viz_world_cloud_callback(self, msg: PointCloud2) -> None:  # FAST-LIO 世界系 viz 点云回调。
        cloud = self._pointcloud_to_dict(msg, "/fastlio2/viz_world_cloud", "odom")  # 转成显示坐标系 JSON。
        cloud["_received_at_monotonic"] = time.monotonic()
        with self._lock:  # 写共享缓存时加锁。
            self._latest_world_cloud = cloud  # 只保留最新帧，历史帧由前端负责累积。

    def _viz_body_cloud_callback(self, msg: PointCloud2) -> None:  # FAST-LIO body 当前帧点云回调。
        cloud = self._pointcloud_to_dict(msg, "/fastlio2/viz_body_cloud", self.body_frame)  # 转成显示坐标系 JSON。
        cloud["_received_at_monotonic"] = time.monotonic()
        with self._lock:  # 写共享缓存时加锁。
            self._latest_body_cloud = cloud  # 保存最新 body 当前帧显示点云。

    def _pointcloud_to_dict(self, msg: PointCloud2, topic: str, default_source_frame: str) -> Dict[str, object]:
        source_frame = _normalize_frame(msg.header.frame_id, default_source_frame)  # 点云原始 frame。
        raw_points = _read_pointcloud2_xyz(msg)  # 使用标准库解析 xyz，避免 numpy 依赖。
        points, frame_id, transform_applied, transform_error = self._transform_points_for_display(raw_points, source_frame)
        map_coordinate_ready = (
            frame_id == self.display_frame
            and transform_error is None
            and (transform_applied or source_frame == self.display_frame)
        )
        return {  # 组织前端点云响应。
            "header": {**_header_to_dict(msg.header), "frame_id": frame_id},  # 返回已转换 frame。
            "topic": topic,  # 数据来源话题。
            "points": points,  # 限量后的点列表。
            "count": len(points),  # 实际返回点数。
            "max_points": self.max_cloud_points,  # 前端点数上限。
            "source_frame": source_frame,  # 原始 ROS frame，供诊断。
            "display_frame": frame_id,  # 前端实际绘制 frame。
            "transform_applied": transform_applied,  # 是否在后端完成了 TF 转换。
            "transform_error": transform_error,  # 无法转换时保留错误信息。
            "map_coordinate_ready": map_coordinate_ready,  # 仅 true 时允许与静态 PCD 地图共同用于选点。
        }

    def _odom_to_dict(self, odom: Odometry) -> Dict[str, object]:  # 返回已尽量转换到显示坐标系的 Odometry。
        raw = {
            "header": _header_to_dict(odom.header),
            "child_frame_id": odom.child_frame_id,
            "pose": {
                "pose": {
                    "position": _position_to_dict(odom.pose.pose.position),
                    "orientation": _orientation_to_dict(odom.pose.pose.orientation),
                },
                "covariance": list(odom.pose.covariance),
            },
            "twist": {
                "twist": {
                    "linear": _position_to_dict(odom.twist.twist.linear),
                    "angular": _position_to_dict(odom.twist.twist.angular),
                },
                "covariance": list(odom.twist.covariance),
            },
            "source_frame": _normalize_frame(odom.header.frame_id, self.fallback_display_frame),
            "display_frame": _normalize_frame(odom.header.frame_id, self.fallback_display_frame),
            "transform_applied": False,
            "transform_error": None,
            "map_coordinate_ready": False,
        }
        transform, frame_id, transform_error = self._lookup_display_transform(self.body_frame)
        if transform is None:
            raw["transform_error"] = transform_error
            return raw
        raw["header"]["frame_id"] = frame_id
        raw["child_frame_id"] = self.body_frame
        raw["pose"]["pose"]["position"] = _position_to_dict(transform.translation)
        raw["pose"]["pose"]["orientation"] = _orientation_to_dict(transform.rotation)
        raw["display_frame"] = frame_id
        raw["transform_applied"] = True
        raw["map_coordinate_ready"] = frame_id == self.display_frame
        return raw

    def _transform_points_for_display(
        self,
        points: List[Dict[str, float]],
        source_frame: str,
    ) -> Tuple[List[Dict[str, float]], str, bool, Optional[str]]:
        transform, frame_id, transform_error = self._lookup_display_transform(source_frame)
        if transform is None:
            return points, frame_id, False, transform_error
        return _apply_transform(points, transform), frame_id, True, None

    def _lookup_display_transform(self, source_frame: str):
        source_frame = _normalize_frame(source_frame, self.fallback_display_frame)
        candidates = []
        for frame in (self.display_frame, self.fallback_display_frame):
            normalized = _normalize_frame(frame, "")
            if normalized and normalized not in candidates:
                candidates.append(normalized)

        last_error: Optional[str] = None
        for target_frame in candidates:
            if source_frame == target_frame:
                return None, target_frame, None
            if self.tf_buffer is None:
                last_error = "tf_buffer unavailable"
                continue
            try:
                time_arg = RosTime() if RosTime is not None else None
                tf = self.tf_buffer.lookup_transform(target_frame, source_frame, time_arg)
                return tf.transform, target_frame, None
            except Exception as exc:  # TF 不可用时尝试下一个显示 frame。
                last_error = str(exc)
        return None, source_frame, last_error

    @staticmethod
    def _payload_stamp(payload: Optional[Dict[str, object]]) -> Optional[float]:
        if not payload:
            return None
        header = payload.get("header")
        if not isinstance(header, dict):
            return None
        stamp = header.get("stamp")
        return float(stamp) if isinstance(stamp, (int, float)) else None

    def _latest_trajectory_stamp(self) -> Optional[float]:
        point_stamps = self._trajectory_payload.get("_point_stamps", [])
        if point_stamps:
            return float(point_stamps[-1])
        return None

    def _cloud_health_locked(self, payload: Dict[str, object]) -> Dict[str, object]:
        received_at = payload.get("_received_at_monotonic")
        return {
            "received": isinstance(received_at, (int, float)),
            "stamp": self._payload_stamp(payload),
            "point_count": int(payload.get("count", 0)),
            "source_frame": payload.get("source_frame"),
            "display_frame": payload.get("display_frame"),
            "transform_error": payload.get("transform_error"),
            "map_coordinate_ready": bool(payload.get("map_coordinate_ready", False)),
        }

    def _session_is_active_locked(self, navigation_visual_session_id: int) -> bool:
        return navigation_visual_session_id == self._active_navigation_visual_session_id

    def _session_allows_payload_locked(
        self,
        navigation_visual_session_id: Optional[int],
        stream_name: str,
        payload: Optional[Dict[str, object]],
    ) -> bool:
        if navigation_visual_session_id is None:
            return True
        if not self._session_is_active_locked(navigation_visual_session_id):
            return False
        baseline = self._navigation_visual_baseline.get(stream_name)
        stamp = self._payload_stamp(payload)
        return stamp is not None and (baseline is None or stamp > baseline)

    def _empty_viz_cloud(self, topic: str, frame_id: str) -> Dict[str, object]:  # 生成空点云响应。
        frame_id = _normalize_frame(frame_id, self.fallback_display_frame)
        return {  # 空响应仍保持字段完整。
            "header": {"seq": 0, "stamp": 0.0, "frame_id": frame_id},  # 保留对应点云坐标系。
            "topic": topic,  # 默认来源话题。
            "points": [],  # 尚无点云。
            "count": 0,  # 点数为 0。
            "max_points": self.max_cloud_points,  # 返回配置上限。
            "source_frame": frame_id,
            "display_frame": frame_id,
            "transform_applied": False,
            "transform_error": None,
            "map_coordinate_ready": False,
        }

    def _empty_trajectory(self, frame_id: str) -> Dict[str, object]:  # 生成空轨迹响应。
        frame_id = _normalize_frame(frame_id, self.fallback_display_frame)
        return {
            "points": [],
            "count": 0,
            "source_frame": frame_id,
            "display_frame": frame_id,
            "frame_id": frame_id,
            "transform_applied": False,
            "transform_error": None,
        }

    def _empty_odom_message(self) -> Dict[str, object]:  # 生成空里程计响应。
        return {  # 结构与 nav_msgs/Odometry JSON 一致。
            "header": {"seq": 0, "stamp": 0.0, "frame_id": "odom"},  # 默认 header。
            "child_frame_id": "body",  # 默认机器人本体系。
            "pose": {  # pose 字段。
                "pose": {  # PoseWithCovariance.pose。
                    "position": {"x": 0.0, "y": 0.0, "z": 0.0},  # 默认原点。
                    "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},  # 默认无旋转。
                },
                "covariance": [0.0] * 36,  # 默认协方差。
            },
            "twist": {  # twist 字段。
                "twist": {  # TwistWithCovariance.twist。
                    "linear": {"x": 0.0, "y": 0.0, "z": 0.0},  # 默认线速度。
                    "angular": {"x": 0.0, "y": 0.0, "z": 0.0},  # 默认角速度。
                },
                "covariance": [0.0] * 36,  # 默认协方差。
            },
        }
