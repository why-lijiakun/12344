import tempfile  # 使用临时目录隔离日志文件。
import unittest  # 使用标准库 unittest，避免新增测试依赖。
from pathlib import Path  # 使用 Path 表达临时工作区路径。

from navigation_process import NavigationLaunchConfig, NavigationProcessManager  # 导航 launch 管理入口。


class FakeProcess:  # 用假进程替代真实 ros2 launch。
    def __init__(self, pid=2468):  # 允许测试指定进程号。
        self.pid = pid  # 暴露 pid 给进程管理器记录。
        self.returncode = None  # None 表示进程仍在运行。

    def poll(self):  # 模拟 subprocess.Popen.poll。
        return self.returncode  # 返回当前进程状态。

    def wait(self, timeout=None):  # 模拟 subprocess.Popen.wait。
        self.returncode = 0  # 等待后认为进程退出。
        return self.returncode  # 返回退出码。


class NavigationProcessManagerTest(unittest.TestCase):  # 覆盖导航 launch 管理行为。
    def test_start_builds_bringup_launch_with_selected_topology(self):  # Task 11 后 Web 入口应切到统一 bringup。
        created_commands = []  # 收集传给 Popen 的命令。

        def fake_popen(command, **kwargs):  # 拦截 Popen 调用。
            created_commands.append((command, kwargs))  # 记录命令和参数。
            return FakeProcess()  # 返回一个仍在运行的假进程。

        with tempfile.TemporaryDirectory() as tmp_dir:  # 给日志建临时目录。
            manager = NavigationProcessManager(  # 构造被测管理器。
                source_root=Path(tmp_dir),  # 源码根不参与命令断言。
                workspace_setup=Path("/workspace/install/setup.bash"),  # 模拟工作空间 setup。
                ros_setup=Path("/opt/ros/humble/setup.bash"),  # 模拟 ROS setup。
                log_dir=Path(tmp_dir) / "logs",  # 指向临时日志目录。
                popen_factory=fake_popen,  # 注入假 Popen。
                getpgid=lambda pid: pid,  # 测试中让进程组 id 等于 pid。
                killpg=lambda pgid, sig: None,  # 测试中不向真实系统发信号。
            )

            state = manager.start(  # 启动导航 launch。
                NavigationLaunchConfig(  # 传入完整 PCD 和 topology.json 路径。
                    map_path="/maps/lab_a/pgo_global_map.pcd",
                    topology_file="/maps/lab_a/topology.json",
                    start_g1_bridge=False,
                )
            )
            manager.stop()  # 停止假进程并释放日志句柄。

        command_text = created_commands[0][0][2]  # bash -lc 的第三个参数是真实命令文本。
        self.assertIn("ros2 launch unitree_navigation_bringup navigation_g1.launch.py", command_text)  # 确认启动统一 bringup。
        self.assertIn("map_dir:=/maps/lab_a", command_text)  # bringup 使用地图目录推导 localizer/topology。
        self.assertIn("topology_file:=/maps/lab_a/topology.json", command_text)  # 确认传入地图绑定拓扑文件。
        self.assertIn("start_localizer:=true", command_text)  # managed 模式下 bringup 负责启动 localizer。
        self.assertIn("start_safety_supervisor:=true", command_text)  # Web 导航始终保留独立 supervisor。
        self.assertIn("start_bridge:=false", command_text)  # 调用方显式关闭时不得启动 Unitree bridge。
        self.assertNotIn("nav2" + "_g1.launch.py", command_text)  # 后端导航进程不再直接启动 Nav2 launch。
        self.assertNotIn("unitree_topo_nav topo_nav_g1.launch.py", command_text)  # Web 不再直接启动 topo_nav launch。
        self.assertEqual(state.pid, 2468)  # 确认保存了导航 launch pid。

    def test_start_uses_go2_bringup_launch_and_common_bridge_argument(self):  # Go2 也走 bringup 统一参数。
        created_commands = []  # 收集传给 Popen 的命令。

        def fake_popen(command, **kwargs):  # 拦截 Popen 调用。
            created_commands.append((command, kwargs))  # 记录命令和参数。
            return FakeProcess()  # 返回一个仍在运行的假进程。

        with tempfile.TemporaryDirectory() as tmp_dir:  # 给日志建临时目录。
            manager = NavigationProcessManager(  # 构造被测管理器。
                source_root=Path(tmp_dir),  # 源码根不参与命令断言。
                workspace_setup=Path("/workspace/install/setup.bash"),  # 模拟工作空间 setup。
                ros_setup=Path("/opt/ros/humble/setup.bash"),  # 模拟 ROS setup。
                log_dir=Path(tmp_dir) / "logs",  # 指向临时日志目录。
                popen_factory=fake_popen,  # 注入假 Popen。
                getpgid=lambda pid: pid,  # 测试中让进程组 id 等于 pid。
                killpg=lambda pgid, sig: None,  # 测试中不向真实系统发信号。
            )

            manager.start(  # 启动 Go2 拓扑导航 launch。
                NavigationLaunchConfig(
                    map_path="/maps/lab_a/pgo_global_map.pcd",
                    launch_file="navigation_go2.launch.py",
                    start_g1_bridge=False,
                )
            )
            manager.stop()  # 停止假进程并释放日志句柄。

        command_text = created_commands[0][0][2]  # bash -lc 的第三个参数是真实命令文本。
        self.assertIn("ros2 launch unitree_navigation_bringup navigation_go2.launch.py", command_text)  # 确认启动 Go2 bringup。
        self.assertIn("start_bridge:=false", command_text)  # 显式关闭仍使用 bringup 统一 bridge 参数名。
        self.assertNotIn("start_g1_bridge", command_text)  # 避免把 G1 参数传给 Go2 launch。
        self.assertNotIn("start_go2_bridge", command_text)  # 避免绕过 bringup 直接传 topo bridge 参数。

    def test_start_passes_topo_params_through_bringup_override(self):  # 自定义 topo 参数要走 bringup override。
        created_commands = []

        def fake_popen(command, **kwargs):
            created_commands.append((command, kwargs))
            return FakeProcess()

        with tempfile.TemporaryDirectory() as tmp_dir:
            manager = NavigationProcessManager(
                source_root=Path(tmp_dir),
                workspace_setup=Path("/workspace/install/setup.bash"),
                ros_setup=Path("/opt/ros/humble/setup.bash"),
                log_dir=Path(tmp_dir) / "logs",
                popen_factory=fake_popen,
                getpgid=lambda pid: pid,
                killpg=lambda pgid, sig: None,
            )

            manager.start(
                NavigationLaunchConfig(
                    map_path="/maps/lab_a/pgo_global_map.pcd",
                    topo_nav_params_file="/tmp/custom_topo.yaml",
                )
            )
            manager.stop()

        command_text = created_commands[0][0][2]
        self.assertIn("topo_nav_params_file:=/tmp/custom_topo.yaml", command_text)
        self.assertNotIn(" params_file:=/tmp/custom_topo.yaml", command_text)

    def test_default_bridge_start_enables_supervisor_gate(self):  # 默认启动 bridge 时必须经过独立 supervisor。
        created_commands = []

        def fake_popen(command, **kwargs):
            created_commands.append((command, kwargs))
            return FakeProcess()

        with tempfile.TemporaryDirectory() as tmp_dir:
            manager = NavigationProcessManager(
                source_root=Path(tmp_dir),
                workspace_setup=Path("/workspace/install/setup.bash"),
                ros_setup=Path("/opt/ros/humble/setup.bash"),
                log_dir=Path(tmp_dir) / "logs",
                popen_factory=fake_popen,
                getpgid=lambda pid: pid,
                killpg=lambda pgid, sig: None,
            )

            manager.start(
                NavigationLaunchConfig(
                    map_path="/maps/lab_a/pgo_global_map.pcd",
                )
            )
            manager.stop()

        command_text = created_commands[0][0][2]
        self.assertIn("start_safety_supervisor:=true", command_text)
        self.assertIn("start_bridge:=true", command_text)


if __name__ == "__main__":  # 允许直接运行本测试文件。
    unittest.main()  # 执行 unittest 主入口。
