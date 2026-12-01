import tempfile  # 使用临时目录隔离测试日志。
import unittest  # 使用标准库 unittest，避免增加后端测试依赖。
from pathlib import Path  # 使用 Path 让路径拼接更清晰。

from relocalization_process import RelocalizationLaunchConfig, RelocalizationProcessManager  # 测试重定位 launch 管理入口。


class FakeProcess:  # 用假进程替代真实 ros2 launch。
    def __init__(self, pid=4321):  # 允许测试指定进程号。
        self.pid = pid  # 暴露 pid 给进程管理器记录。
        self.returncode = None  # None 表示进程仍在运行。

    def poll(self):  # 模拟 subprocess.Popen.poll。
        return self.returncode  # 返回当前进程状态。

    def wait(self, timeout=None):  # 模拟 subprocess.Popen.wait。
        self.returncode = 0  # 第一次等待后认为进程正常退出。
        return self.returncode  # 返回退出码。


class RelocalizationProcessManagerTest(unittest.TestCase):  # 覆盖重定位 launch 管理行为。
    def test_start_builds_localizer_launch_command_without_rviz(self):  # 开始重定位要生成 localizer launch 命令且默认不开 RViz。
        created_commands = []  # 收集传给 Popen 的命令。

        def fake_popen(command, **kwargs):  # 拦截 Popen 调用。
            created_commands.append((command, kwargs))  # 记录命令和参数。
            return FakeProcess()  # 返回一个仍在运行的假进程。

        with tempfile.TemporaryDirectory() as tmp_dir:  # 给日志建临时工作区。
            manager = RelocalizationProcessManager(  # 构造被测管理器。
                source_root=Path(tmp_dir),  # 源码根不参与命令断言。
                workspace_setup=Path("/workspace/install/setup.bash"),  # 模拟工作空间 setup。
                ros_setup=Path("/opt/ros/humble/setup.bash"),  # 模拟 ROS setup。
                log_dir=Path(tmp_dir) / "logs",  # 指向临时日志目录。
                popen_factory=fake_popen,  # 注入假 Popen。
                getpgid=lambda pid: pid,  # 测试中让进程组 id 等于 pid。
                killpg=lambda pgid, sig: None,  # 测试中不向真实系统进程发信号。
            )

            state = manager.start(RelocalizationLaunchConfig(map_path="/maps/demo/pgo_global_map.pcd"))  # 启动默认重定位配置。
            manager.stop()  # 关闭假进程并释放日志句柄。

        command_text = created_commands[0][0][2]  # bash -lc 的第三个参数是真实命令文本。
        self.assertIn("ros2 launch localizer localizer_launch.py", command_text)  # 确认启动 localizer launch。
        self.assertIn("use_localizer_rviz:=false", command_text)  # 确认默认关闭本机 RViz。
        self.assertIn("robot_profile:=g1", command_text)  # Web 和终端必须通过同一个 G1 profile 选择 LIO/localizer YAML。
        self.assertIn("map:=/maps/demo/pgo_global_map", command_text)  # 确认 map 参数去掉 .pcd 后缀。
        self.assertEqual(state.pid, 4321)  # 确认保存了重定位进程 pid。


if __name__ == "__main__":  # 允许直接运行本测试文件。
    unittest.main()  # 执行 unittest 主入口。
