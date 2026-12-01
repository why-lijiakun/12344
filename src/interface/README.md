# interface

`interface` 集中定义建图、重定位和地图处理链路使用的 ROS 2 service。该包只生成接口，不包含运行节点。

## 重定位与地图预加载

`Relocalize.srv` 接收地图 PCD 路径和完整 `xyz/rpy` 初值：

- `use_z=false` 时，localizer 使用实时 LIO 高度；`use_z=true` 时使用请求中的 `z`。
- `use_roll_pitch=false` 时，是否保留实时 LIO `roll/pitch` 由 localizer profile 决定。
- `use_roll_pitch=true` 时，使用请求中的 `roll/pitch`，供复合拓扑地图热切换传入完整 6D 相对位姿。

`PreloadMap.srv` 通过 `/localizer/preload_map` 预加载 PCD，并返回当前缓存地图数量。当前 localizer 最多缓存两张地图的粗/细 ICP target；预加载不切换 active map。

## 接口列表

- `SaveMaps.srv`：保存 PGO 地图。
- `Relocalize.srv`：切换/激活地图并提交重定位初值。
- `PreloadMap.srv`：预加载地图 ICP target。
- `IsValid.srv`：查询重定位锁定状态。
- `GenerateMap.srv`、`RefineMap.srv`、`SavePoses.srv`：地图生成和精修链路接口。

修改 `.srv` 后需要重新编译本包以及所有生产者和消费者：

```bash
colcon build --packages-select interface localizer unitree_topo_nav
```
