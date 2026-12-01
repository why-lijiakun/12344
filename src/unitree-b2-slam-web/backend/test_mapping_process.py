import tempfile  # 使用临时目录隔离测试日志文件。
import unittest  # 使用标准库 unittest，避免给后端新增测试依赖。
from pathlib import Path  # 使用 Path 让测试路径拼接更清晰。

from mapping_process import MappingLaunchConfig, MappingProcessManager  # 测试建图进程管理入口。


class FakeProcess:  # 用假进程替代真实 ros2 launch。
    def __init__(self, pid=1234):  # 允许测试指定进程号。
        self.pid = pid  # 暴露 pid 给进程管理器记录。
        self.wait_calls = []  # 记录 wait 调用，验证停止流程。
        self.returncode = None  # None 表示进程仍在运行。

    def poll(self):  # 模拟 subprocess.Popen.poll。
        return self.returncode  # 返回当前进程状态。

    def wait(self, timeout=None):  # 模拟 subprocess.Popen.wait。
        self.wait_calls.append(timeout)  # 保存 timeout，方便断言。
        self.returncode = 0  # 第一次等待后认为进程正常退出。
        return self.returncode  # 返回退出码。


class MappingProcessManagerTest(unittest.TestCase):  # 覆盖建图 launch 管理行为。
    def test_start_builds_mapping_launch_command_without_local_rviz(self):  # 开始建图要生成固定 launch 命令且不启动本机 RViz。
        created_commands = []  # 收集传给 Popen 的命令。

        def fake_popen(command, **kwargs):  # 拦截 Popen 调用。
            created_commands.append((command, kwargs))  # 记录命令和参数。
            return FakeProcess()  # 返回一个仍在运行的假进程。

        with tempfile.TemporaryDirectory() as tmp_dir:  # 给日志和 YAML 建临时工作区。
            src_root = Path(tmp_dir) / "src"  # 模拟 ROS 工作空间 src。
            config_dir = src_root / "fastlio2" / "config"  # 模拟 FAST-LIO 配置目录。
            config_dir.mkdir(parents=True)  # 创建配置目录。
            (config_dir / "fastlio_g1.yaml").write_text(  # 写入只含 viz 参数的测试 YAML。
                "visual_publish_period: 0.25\nvisual_cloud_resolution: 0.45\n",
                encoding="utf-8",
            )
            manager = MappingProcessManager(  # 构造被测管理器。
                source_root=src_root,  # 指向临时源码根。
                workspace_setup=Path("/workspace/install/setup.bash"),  # 模拟工作空间 setup。
                ros_setup=Path("/opt/ros/humble/setup.bash"),  # 模拟 ROS setup。
                log_dir=Path(tmp_dir) / "logs",  # 指向临时日志目录。
                popen_factory=fake_popen,  # 注入假 Popen。
                getpgid=lambda pid: pid,  # 测试中让进程组 id 等于 pid。
                killpg=lambda pgid, sig: None,  # 测试中不向真实系统进程发信号。
            )

            state = manager.start(MappingLaunchConfig(map_name="demo", save_dir="/maps/demo"))  # 启动带保存目录的建图配置。
            manager.stop()  # 关闭假进程并释放日志句柄。

        command_text = created_commands[0][0][2]  # bash -lc 的第三个参数是真实命令文本。
        self.assertIn("ros2 launch pgo pgo_g1.launch.py", command_text)  # 确认启动 G1 PGO launch。
        self.assertIn("rviz:=false", command_text)  # 确认默认关闭本机 RViz，显示交给前端。
        self.assertEqual(state.pid, 1234)  # 确认保存了建图进程 pid。
        self.assertEqual(state.config.map_name, "demo")  # 确认记录了前端传入的地图名。
        self.assertEqual(state.config.save_dir, "/maps/demo")  # 确认记录了后续 /pgo/save_maps 使用的目录。
        self.assertEqual(state.global_map_name, "pgo_global_map.pcd")  # 确认读取了 PGO 全局地图文件名。
        self.assertEqual(state.viz["visual_publish_period"], 0.25)  # 确认读取显示发布周期。
        self.assertEqual(state.viz["visual_cloud_resolution"], 0.45)  # 确认读取显示点云体素分辨率。

    def test_start_rejects_duplicate_running_mapping(self):  # 已有建图进程时不能重复启动。
        with tempfile.TemporaryDirectory() as tmp_dir:  # 使用临时目录隔离日志。
            manager = MappingProcessManager(  # 构造被测管理器。
                source_root=Path(tmp_dir),  # 源码根不参与本测试。
                workspace_setup=Path("/workspace/install/setup.bash"),  # 模拟工作空间 setup。
                ros_setup=Path("/opt/ros/humble/setup.bash"),  # 模拟 ROS setup。
                log_dir=Path(tmp_dir) / "logs",  # 指向临时日志目录。
                popen_factory=lambda command, **kwargs: FakeProcess(),  # 每次启动都返回运行进程。
                getpgid=lambda pid: pid,  # 测试中让进程组 id 等于 pid。
                killpg=lambda pgid, sig: None,  # 测试中不向真实系统进程发信号。
            )
            manager.start(MappingLaunchConfig())  # 第一次启动成功。

            with self.assertRaises(RuntimeError):  # 第二次启动应该被拒绝。
                manager.start(MappingLaunchConfig())  # 尝试重复启动。
            manager.stop()  # 关闭假进程并释放日志句柄。

    def test_stop_sends_sigint_to_process_group(self):  # 停止建图要对整个 launch 进程组发 SIGINT。
        signals = []  # 记录发给进程组的信号。

        with tempfile.TemporaryDirectory() as tmp_dir:  # 使用临时目录隔离日志。
            manager = MappingProcessManager(  # 构造被测管理器。
                source_root=Path(tmp_dir),  # 源码根不参与本测试。
                workspace_setup=Path("/workspace/install/setup.bash"),  # 模拟工作空间 setup。
                ros_setup=Path("/opt/ros/humble/setup.bash"),  # 模拟 ROS setup。
                log_dir=Path(tmp_dir) / "logs",  # 指向临时日志目录。
                popen_factory=lambda command, **kwargs: FakeProcess(pid=2222),  # 返回固定 pid。
                getpgid=lambda pid: 3333,  # 模拟 pid 到进程组 id 的映射。
                killpg=lambda pgid, sig: signals.append((pgid, sig)),  # 记录进程组信号。
            )
            manager.start(MappingLaunchConfig())  # 先启动建图进程。
            stopped = manager.stop()  # 再停止建图进程。

        self.assertTrue(stopped.was_running)  # 确认停止前进程存在。
        self.assertEqual(signals[0][0], 3333)  # 确认目标是 launch 进程组。


if __name__ == "__main__":  # 允许直接运行本测试文件。
    unittest.main()  # 执行 unittest 主入口。
