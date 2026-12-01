import tempfile  # 使用临时目录隔离地图目录测试。
import unittest  # 使用标准库 unittest，避免引入额外测试依赖。
from pathlib import Path  # 使用 Path 处理测试地图文件路径。

from map_catalog import MapCatalog, load_slam_web_config  # 地图目录管理入口。


class MapCatalogTest(unittest.TestCase):  # 覆盖 Web 地图资源管理行为。
    def test_missing_config_defaults_to_bringup_navigation_launch(self):  # 缺省配置也应指向 Task 11 bringup 入口。
        with tempfile.TemporaryDirectory() as tmp_dir:  # 创建没有 slam_web.yaml 的项目根。
            config = load_slam_web_config(Path(tmp_dir))  # 读取缺省配置。

        self.assertEqual(config.navigation_launch_file, "navigation_g1.launch.py")  # 默认不再暴露旧 topo_nav launch。

    def test_list_maps_returns_only_folders_with_global_pcd(self):  # 只把有全局 PCD 的文件夹当作有效地图。
        with tempfile.TemporaryDirectory() as tmp_dir:  # 创建隔离项目目录。
            project_root = Path(tmp_dir)  # 模拟 unitree-b2-slam-web 项目根。
            maps_root = project_root / "maps"  # 模拟默认地图根目录。
            good_map = maps_root / "lab_a"  # 有效地图目录。
            bad_map = maps_root / "empty"  # 缺少 PCD 的目录。
            good_map.mkdir(parents=True)  # 创建有效地图目录。
            bad_map.mkdir(parents=True)  # 创建无效地图目录。
            (good_map / "pgo_global_map.pcd").write_text("pcd", encoding="utf-8")  # 写入全局 PCD。
            (good_map / "pgo_global_map.yaml").write_text("yaml", encoding="utf-8")  # 写入 2D 地图 YAML。

            catalog = MapCatalog(project_root=project_root, map_root=maps_root)  # 构造地图目录管理器。
            maps = catalog.list_maps()  # 扫描地图目录。

        self.assertEqual([entry["name"] for entry in maps], ["lab_a"])  # 确认只返回有效地图。
        self.assertTrue(maps[0]["has_pcd"])  # 确认 PCD 状态正确。
        self.assertTrue(maps[0]["has_yaml"])  # 确认 YAML 状态正确。
        self.assertEqual(maps[0]["pcd_path"], str(good_map / "pgo_global_map.pcd"))  # 确认 PCD 路径。

    def test_delete_map_rejects_path_traversal(self):  # 删除地图时不能越过地图根目录。
        with tempfile.TemporaryDirectory() as tmp_dir:  # 创建隔离项目目录。
            project_root = Path(tmp_dir)  # 模拟项目根。
            maps_root = project_root / "maps"  # 模拟地图根目录。
            maps_root.mkdir(parents=True)  # 创建地图根目录。
            catalog = MapCatalog(project_root=project_root, map_root=maps_root)  # 构造地图目录管理器。

            with self.assertRaises(ValueError):  # 路径穿越应该被拒绝。
                catalog.delete_map("../outside")  # 尝试删除地图根目录外的路径。

    def test_delete_map_removes_entire_map_folder(self):  # 删除地图时要删除整个地图目录。
        with tempfile.TemporaryDirectory() as tmp_dir:  # 创建隔离项目目录。
            project_root = Path(tmp_dir)  # 模拟项目根。
            maps_root = project_root / "maps"  # 模拟默认地图根目录。
            map_dir = maps_root / "lab_a"  # 被删除的地图目录。
            patches_dir = map_dir / "patches"  # 地图内部子目录。
            patches_dir.mkdir(parents=True)  # 创建完整目录树。
            (map_dir / "pgo_global_map.pcd").write_text("pcd", encoding="utf-8")  # 必需 PCD。
            (map_dir / "topology.json").write_text("{}", encoding="utf-8")  # 拓扑文件。
            (patches_dir / "0.pcd").write_text("patch", encoding="utf-8")  # 子目录内容。
            catalog = MapCatalog(project_root=project_root, map_root=maps_root)  # 构造地图目录管理器。

            info = catalog.delete_map("lab_a")  # 执行删除。

            self.assertEqual(info["name"], "lab_a")  # 返回被删除地图信息。
            self.assertFalse(map_dir.exists())  # 整个目录树都应删除。


if __name__ == "__main__":  # 允许直接运行本测试文件。
    unittest.main()  # 执行 unittest 主入口。
