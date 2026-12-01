# unitree_navigation

`unitree_navigation` 是宇树导航栈的 ROS 2 聚合包。它不包含运行节点、launch、参数或库代码，只通过 `exec_depend` 聚合当前已实现的导航运行包，方便后续安装和依赖整套导航栈。

当前聚合：

- `unitree_navigation_bringup`
- `unitree_navigation_msgs`
- `unitree_nav_safety`
- `unitree_topo_nav`
- `unitree_cmd_vel_bridge`

`unitree_local_planner` 仍是未来任务，本轮不创建也不加入依赖。

## 测试

```bash
colcon build --packages-select unitree_navigation --cmake-args -DCMAKE_BUILD_TYPE=Debug
ctest --test-dir build/unitree_navigation --output-on-failure
```
