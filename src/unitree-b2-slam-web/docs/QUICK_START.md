# Unitree B2 SLAM Web UI 快速开始

## 后端

```bash
source /opt/ros/humble/setup.bash
source ~/test_ws/install/setup.bash
cd ~/test_ws/src/unitree-b2-slam-web/backend
source .venv/bin/activate
python main.py
```

后端地址：

- API: `http://localhost:8000`
- Swagger: `http://localhost:8000/docs`
- 健康检查: `http://localhost:8000/health`

后端现在只使用真实 ROS2 接口，不提供模拟模式。

## 前端

```bash
cd ~/test_ws/src/unitree-b2-slam-web/frontend
npm install
npm run dev
```

前端地址默认是 `http://localhost:5173`。

## 建图

点击“开始建图”后，后端执行：

```bash
ros2 launch pgo pgo_g1.launch.py use_lio:=true rviz:=false lio_config_file:=fastlio_g1.yaml pgo_config_file:=pgo_g1.yaml
```

点击“停止建图”后，后端先调用：

```bash
ros2 service call /pgo/save_maps interface/srv/SaveMaps "{file_path: '<save_dir>', save_patches: true}"
```

然后关闭建图 launch 进程组。

## 地图保存规则

- 填 `map_name`：生成的地图文件夹名就是这个名字。
- 填 `save_root`：最终目录是 `save_root/map_name`。
- 填 `save_dir`：直接使用完整目录，优先级最高。
- 都不填：默认使用 `unitree-b2-slam-web/maps/map_<时间>`。

PGO 的全局 PCD 文件名来自 `pgo/config/pgo_g1.yaml` 的 `global_map_name`，当前通常是 `pgo_global_map.pcd`。

## 重定位

点击“开始重定位”后，后端执行：

```bash
ros2 launch localizer localizer_launch.py use_localizer_rviz:=false robot_profile:=g1 map:=<pcd前缀>
```

点击“设置初始位姿”后，后端调用：

```bash
ros2 service call /localizer/relocalize interface/srv/Relocalize "{pcd_path: '<pcd>', x: 0.0, y: 0.0, z: 0.0, yaw: 0.0, pitch: 0.0, roll: 0.0}"
```

点击“检查锁定”后，后端调用 `/localizer/relocalize_check`。

## 3D 可视化

前端 3D 视图只显示真实 topic 经后端转成 JSON 的数据：

- `/fastlio2/lio_odom`
- `/fastlio2/lio_path`
- `/fastlio2/viz_world_cloud`
- `/fastlio2/viz_body_cloud`

其中 `viz_world_cloud` 是暗色世界累积点云，`viz_body_cloud` 是亮色当前帧 body 点云。前端用 `/fastlio2/lio_odom` 把 body 当前帧变换到世界坐标中显示；后端再限制单次返回点数，避免浏览器卡顿。

可视化页支持类似 RViz `2D Pose Estimate` 的重定位选点：进入选点模式后，在地面点击并拖动设置位置和 yaw，再点击“发送位姿”调用 `/api/reloc/init`。
