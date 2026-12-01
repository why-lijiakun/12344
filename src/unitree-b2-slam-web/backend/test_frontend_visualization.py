import struct  # 用于生成测试 PCD 二进制点数据。
import tempfile  # 使用临时目录保存测试 PCD。
import unittest  # 使用标准库 unittest，避免新增测试依赖。
from pathlib import Path  # 使用 Path 处理临时文件路径。
from types import SimpleNamespace  # 构造轻量 ROS-like 测试对象。

from frontend_visualization import FrontendVisualizationBridge, load_pcd_file  # 测试前端可视化入口。


def _stamp(seconds=1.25):  # 构造 ROS header stamp 的最小字段。
    sec = int(seconds)
    nanosec = int(round((seconds - sec) * 1_000_000_000))
    return SimpleNamespace(sec=sec, nanosec=nanosec)


def _header(frame_id: str, seconds=1.25):  # 构造 ROS header 的最小字段。
    return SimpleNamespace(stamp=_stamp(seconds), frame_id=frame_id)


def _identity_rotation():  # 构造无旋转四元数。
    return SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)


class _FakeField:  # PointCloud2 字段描述。
    def __init__(self, name: str, offset: int) -> None:
        self.name = name
        self.offset = offset
        self.datatype = 7  # FLOAT32。


class _FakeNode:  # FrontendVisualizationBridge 只需要 create_subscription。
    def create_subscription(self, *_args, **_kwargs):
        return object()


class _FakeTfBuffer:  # 提供固定 TF，模拟 tf2_ros.Buffer。
    def lookup_transform(self, target_frame, source_frame, _time):
        if target_frame == "map" and source_frame == "body":
            return SimpleNamespace(
                transform=SimpleNamespace(
                    translation=SimpleNamespace(x=10.0, y=-1.0, z=0.5),
                    rotation=_identity_rotation(),
                )
            )
        raise RuntimeError(f"no transform {target_frame} <- {source_frame}")


def _cloud_msg(frame_id: str, points, seconds=1.25):  # 构造最小 PointCloud2-like 对象。
    packed = b"".join(struct.pack("<fff", p[0], p[1], p[2]) for p in points)
    return SimpleNamespace(
        header=_header(frame_id, seconds),
        fields=[_FakeField("x", 0), _FakeField("y", 4), _FakeField("z", 8)],
        is_bigendian=False,
        data=packed,
        height=1,
        width=len(points),
        point_step=12,
        row_step=12 * len(points),
    )


def _path_msg(points):
    poses = [
        SimpleNamespace(
            header=_header("odom", seconds),
            pose=SimpleNamespace(
                position=SimpleNamespace(x=x, y=y, z=0.0),
            ),
        )
        for seconds, x, y in points
    ]
    return SimpleNamespace(
        header=_header("odom", points[-1][0]),
        poses=poses,
    )


class FrontendVisualizationTest(unittest.TestCase):  # 覆盖前端可视化辅助函数。
    def test_frontend_api_client_disables_fixed_timeout_for_large_pcd_preview(self):  # 大 PCD 预览不应被 10 秒前端超时截断。
        api_ts = Path(__file__).resolve().parents[1] / "frontend" / "src" / "services" / "api.ts"
        source = api_ts.read_text(encoding="utf-8")

        self.assertIn("timeout: 0", source)
        self.assertNotIn("timeout: 10000", source)

    def test_load_binary_pcd_without_numpy_dependency(self):  # PCD 预览不应依赖 numpy。
        with tempfile.TemporaryDirectory() as tmp_dir:  # 创建隔离临时目录。
            pcd_path = Path(tmp_dir) / "demo.pcd"  # 测试 PCD 路径。
            header = (  # 构造最小 binary PCD header。
                "# .PCD v0.7 - Point Cloud Data file format\n"
                "VERSION 0.7\n"
                "FIELDS x y z intensity\n"
                "SIZE 4 4 4 4\n"
                "TYPE F F F F\n"
                "COUNT 1 1 1 1\n"
                "WIDTH 2\n"
                "HEIGHT 1\n"
                "POINTS 2\n"
                "DATA binary\n"
            ).encode("ascii")  # PCD header 使用 ASCII。
            data = struct.pack("<ffffffff", 1.0, 2.0, 3.0, 9.0, 4.0, 5.0, 6.0, 8.0)  # 两个点。
            pcd_path.write_bytes(header + data)  # 写入测试 PCD。

            cloud = load_pcd_file(str(pcd_path), max_points=1)  # 只加载一个点。

        self.assertEqual(cloud["count"], 1)  # 确认 max_points 生效。
        self.assertEqual(cloud["points"][0], {"x": 1.0, "y": 2.0, "z": 3.0})  # 确认 xyz 正确。

    def test_load_binary_pcd_uniformly_samples_full_file_when_limited(self):  # 超过上限时要覆盖整张地图而不是只取开头。
        with tempfile.TemporaryDirectory() as tmp_dir:  # 创建隔离临时目录。
            pcd_path = Path(tmp_dir) / "sampled.pcd"  # 测试 PCD 路径。
            header = (  # 构造 6 个点的 binary PCD。
                "# .PCD v0.7 - Point Cloud Data file format\n"
                "VERSION 0.7\n"
                "FIELDS x y z intensity\n"
                "SIZE 4 4 4 4\n"
                "TYPE F F F F\n"
                "COUNT 1 1 1 1\n"
                "WIDTH 6\n"
                "HEIGHT 1\n"
                "POINTS 6\n"
                "DATA binary\n"
            ).encode("ascii")  # PCD header 使用 ASCII。
            rows = [(float(i), float(i + 10), float(i + 20), 1.0) for i in range(6)]  # 用 x 表达文件顺序。
            pcd_path.write_bytes(header + b"".join(struct.pack("<ffff", *row) for row in rows))  # 写入测试 PCD。

            cloud = load_pcd_file(str(pcd_path), max_points=3)  # 限制到 3 个点。

        self.assertEqual(cloud["raw_count"], 6)  # 返回原始点数，供前端提示采样比例。
        self.assertEqual(cloud["count"], 3)  # 确认仍受 max_points 限制。
        self.assertEqual([point["x"] for point in cloud["points"]], [0.0, 2.0, 5.0])  # 覆盖开头、中间和末尾。
        self.assertEqual(cloud["downsample_method"], "uniform_index")  # 明确这是按文件顺序比例抽样。

    def test_load_binary_pcd_returns_all_points_when_under_limit(self):  # 未达到上限时不能丢点。
        with tempfile.TemporaryDirectory() as tmp_dir:  # 创建隔离临时目录。
            pcd_path = Path(tmp_dir) / "small.pcd"  # 测试 PCD 路径。
            header = (  # 构造 3 个点的 binary PCD。
                "# .PCD v0.7 - Point Cloud Data file format\n"
                "VERSION 0.7\n"
                "FIELDS x y z intensity\n"
                "SIZE 4 4 4 4\n"
                "TYPE F F F F\n"
                "COUNT 1 1 1 1\n"
                "WIDTH 3\n"
                "HEIGHT 1\n"
                "POINTS 3\n"
                "DATA binary\n"
            ).encode("ascii")  # PCD header 使用 ASCII。
            rows = [(float(i), 0.0, 0.0, 1.0) for i in range(3)]  # 三个点。
            pcd_path.write_bytes(header + b"".join(struct.pack("<ffff", *row) for row in rows))  # 写入测试 PCD。

            cloud = load_pcd_file(str(pcd_path), max_points=5)  # 上限大于总点数。

        self.assertEqual(cloud["raw_count"], 3)  # 原始点数正确。
        self.assertEqual(cloud["count"], 3)  # 不应降采样。
        self.assertEqual([point["x"] for point in cloud["points"]], [0.0, 1.0, 2.0])  # 全部返回。
        self.assertEqual(cloud["downsample_method"], "none")  # 没达到上限时不降采样。

    def test_body_cloud_is_transformed_to_display_frame_in_backend(self):  # 前端不再负责 body->map 变换。
        bridge = FrontendVisualizationBridge(_FakeNode(), tf_buffer=_FakeTfBuffer())
        bridge._viz_body_cloud_callback(_cloud_msg("body", [(1.0, 2.0, 3.0)]))

        cloud = bridge.get_viz_cloud_message()["body"]

        self.assertEqual(cloud["header"]["frame_id"], "map")
        self.assertEqual(cloud["source_frame"], "body")
        self.assertEqual(cloud["display_frame"], "map")
        self.assertTrue(cloud["transform_applied"])
        self.assertTrue(cloud["map_coordinate_ready"])
        self.assertIsNone(cloud["transform_error"])
        self.assertEqual(cloud["points"][0], {"x": 11.0, "y": 1.0, "z": 3.5})

    def test_world_cloud_api_returns_only_latest_frame(self):
        bridge = FrontendVisualizationBridge(_FakeNode())
        bridge._viz_world_cloud_callback(_cloud_msg("odom", [(1.0, 2.0, 3.0)], seconds=9.0))
        bridge._viz_world_cloud_callback(_cloud_msg("odom", [(4.0, 5.0, 6.0)], seconds=10.0))

        cloud = bridge.get_viz_cloud_message()["world"]

        self.assertEqual(cloud["count"], 1)
        self.assertEqual(cloud["points"], [{"x": 4.0, "y": 5.0, "z": 6.0}])

    def test_navigation_visual_session_hides_cached_clouds_until_new_data_arrives(self):
        bridge = FrontendVisualizationBridge(_FakeNode())
        bridge._viz_world_cloud_callback(_cloud_msg("odom", [(1.0, 2.0, 3.0)], seconds=10.0))

        session_id = bridge.begin_navigation_visual_session()

        cached = bridge.get_viz_cloud_message(navigation_visual_session_id=session_id)
        self.assertEqual(cached["world"]["count"], 0)

        bridge._viz_world_cloud_callback(_cloud_msg("odom", [(4.0, 5.0, 6.0)], seconds=11.0))
        fresh = bridge.get_viz_cloud_message(navigation_visual_session_id=session_id)
        self.assertEqual(fresh["world"]["points"], [{"x": 4.0, "y": 5.0, "z": 6.0}])

    def test_navigation_visual_session_returns_empty_clouds_after_task_ends(self):
        bridge = FrontendVisualizationBridge(_FakeNode())
        session_id = bridge.begin_navigation_visual_session()
        bridge._viz_body_cloud_callback(_cloud_msg("body", [(1.0, 2.0, 3.0)], seconds=12.0))

        bridge.end_navigation_visual_session(session_id)

        clouds = bridge.get_viz_cloud_message(navigation_visual_session_id=session_id)
        self.assertEqual(clouds["world"]["count"], 0)
        self.assertEqual(clouds["body"]["count"], 0)

    def test_navigation_visual_session_only_returns_path_points_after_its_baseline(self):
        bridge = FrontendVisualizationBridge(_FakeNode())
        bridge._path_callback(_path_msg([(20.0, 1.0, 0.0)]))
        session_id = bridge.begin_navigation_visual_session()
        bridge._path_callback(_path_msg([(20.0, 1.0, 0.0), (21.0, 2.0, 0.0)]))

        trajectory = bridge.get_trajectory_message(navigation_visual_session_id=session_id)

        self.assertEqual(trajectory["points"], [{"x": 2.0, "y": 0.0, "z": 0.0}])

    def test_visualization_health_distinguishes_missing_world_cloud_from_received_cloud(self):
        bridge = FrontendVisualizationBridge(_FakeNode())

        missing = bridge.visualization_health()
        self.assertFalse(missing["world"]["received"])
        self.assertEqual(missing["world"]["point_count"], 0)

        bridge._viz_world_cloud_callback(_cloud_msg("odom", [(4.0, 5.0, 6.0)], seconds=31.0))

        received = bridge.visualization_health()
        self.assertTrue(received["world"]["received"])
        self.assertEqual(received["world"]["stamp"], 31.0)
        self.assertEqual(received["world"]["point_count"], 1)
        self.assertEqual(received["world"]["source_frame"], "odom")
        self.assertEqual(received["world"]["display_frame"], "odom")


if __name__ == "__main__":  # 允许直接运行本测试文件。
    unittest.main()  # 执行 unittest 主入口。
