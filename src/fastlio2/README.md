# fastlio2

本包提供 FAST-LIO2 激光惯性里程计节点，接收 LiDAR 与 IMU，完成 IMU 传播、点云去畸变、
IESKF 更新，并发布 `odom` 下的里程计、TF 和点云。

## 重力与 IMU 加速度标定

A2、G1、Go2 当前统一使用本地实测重力值：

```text
9.7913 m/s^2
```

对应配置均为：

```yaml
imu_acc_scale: 9.7913
```

该配置的前提是三种机器人输入 FAST-LIO 的 `sensor_msgs/msg/Imu.linear_acceleration` 在静止时
模长约为 `1.0`，即使用归一化 `g`，而不是已经换算好的 `m/s^2`。IMU 回调会先将每帧输入乘以
`imu_acc_scale`，再交给 `IMUProcessor` 和 IESKF。

IESKF 内部 `State::gravity`、默认重力向量和缺少 YAML 时的节点默认缩放使用同一个
`9.7913` 常量。这样静止加速度和滤波器重力模型保持一致，避免固定残差被加速度 bias、姿态和
LiDAR 更新长期补偿。

实机启动后应先静止检查：

```text
|scaled linear_acceleration| ~= 9.7913 m/s^2
```

如果原始 IMU 已经输出约 `9.8 m/s^2`，则不能再乘 `9.7913`，否则会把加速度放大约 9.8 倍。

A2 的 LiDAR 到 IMU 平移外参已同步 chen 实机标定值：

```yaml
t_il: [-0.011, -0.02329, 0.04412]
```

该值参与 LiDAR/IMU 杠杆臂补偿和运动去畸变。外参偏差会在转动、加减速和近距离结构匹配时形成
系统性点云误差，并进一步影响 FAST-LIO 里程计和地图质量。A2 的 MID360 输入接口也采用 chen
分支的实机版本：

```yaml
imu_topic: /livox/imu
lidar_topic: /livox/lidar
lidar_msg_type: livox_custom
lidar_model: mid360
lidar_frame: lidar
body_frame: body
publish_lidar_to_body_tf: true
```

因此 A2 直接订阅 `livox_ros_driver2/msg/CustomMsg`，不能再把该 profile 改成
`sensor_msgs/msg/PointCloud2` 或 `/mid360/points`，除非同时更换驱动输出模式和对应解析配置。

## Frame 与 body_cloud 契约

A2、G1、Go2 共用同一套源码和显式 frame 配置结构：

```yaml
lidar_frame: lidar
body_frame: body
publish_lidar_to_body_tf: true
lidar_to_body_xyz: [...]
lidar_to_body_rpy: [...]
```

`lidar_frame`、`body_frame`、`lidar_to_body_xyz` 和 `lidar_to_body_rpy` 是统一配置契约中的
必填项，不再支持缺少 `lidar_frame`、改用 `body_base_frame` 和 `r_il/t_il` 发布 body 点云的旧路径。
不符合新契约的旧 YAML 会在节点启动加载配置时失败。

去畸变后的点仍是 LiDAR 坐标，发布
`/fastlio2/body_cloud` 和 `/fastlio2/viz_body_cloud` 前，节点使用 `lidar_to_body_xyz/rpy`
把点值转换到 `body`，并把消息 `frame_id` 设为 `body`。同一组外参还用于发布
`body -> lidar` 静态 TF。动态里程计和 TF 统一标记为 `odom -> body`。

当前各 profile 的外参值为：

- A2：零平移、零旋转。
- Go2：零平移、零旋转。
- G1：零平移、绕 X 轴旋转 `pi`，把当前 MID360 的 y 右/z 下轴向转换为 body 的 y 左/z 上。

`r_il/t_il` 是 LiDAR 到 IMU 的 IESKF 内部外参，继续用于去畸变、状态估计和雅可比；它不会被
复用为 `body_cloud` 的 LiDAR 到 body 外参。修改任一外参后都必须
静止核对 TF、点云方向和旧地图兼容性，再允许自主运动。

## LiDAR 点到平面姿态雅可比

IESKF 使用右扰动更新 IMU 世界姿态：

```text
R_wi' = R_wi * Exp(delta_theta)
```

点到平面残差对该扰动的姿态雅可比为：

```text
-n^T * R_wi * hat(R_il * p_l + t_il)
```

旋转杠杆臂必须是 LiDAR 点在 IMU 坐标系中的位置 `R_il * p_l + t_il`，不能使用 IMU 的世界位置
`t_wi`。把 `t_wi` 混入该项会使姿态雅可比随机器人离世界原点的距离增长，在大场景中放大 yaw
与 XY 累积误差。

对应回归测试同时检查解析雅可比与中心有限差分一致，并检查雅可比不受世界平移影响。实现仅使用
C++17、Eigen 和项目已有 Sophus API，不依赖 ROS 2 Humble 专属接口，保持 Foxy/Humble 源码兼容。

## 配置文件

```text
config/fastlio_a2.yaml
config/fastlio_g1.yaml
config/fastlio_go2.yaml
```

## 构建与测试

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select fastlio2 --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/fastlio2 --output-on-failure
```

### A2 原始 bag 的实时建图诊断

在工作区根目录执行 `bash scripts/replay_lio_health.sh`。默认以原速回放 11 月 19 日的 Livox/IMU 包，启动实际 lio_node、RViz 和监测器，打印本机专用 ROS_DOMAIN_ID 和唯一的 log/lio_ros_* 目录。支持 `--bag 路径`、`--rate 2`、`--no-rviz`。同一 ROS 域的终端可用 `ros2 run tf2_ros tf2_echo odom body` 查看当前位姿。回放结束后自动输出 summary.json 和 health.png，也可以运行 `/usr/bin/python3 scripts/analyze_lio_health.py 运行目录` 重新分析。

- frames.csv 包含同步扫描的传感器时间、阶段（0 初始化 IMU，1 建初始局部地图，2 匹配）、处理耗时、队列深度、IMU 数量/间隔、姿态和偏置、有效点比例所需计数、首末轮内点 RMS 和 P95、21 维状态的预测/后验对角方差、纯 LiDAR 位姿信息矩阵及谱。状态顺序为 IMU 右扰动旋转、odom 平移、外参旋转、外参平移、速度、陀螺偏置、加计偏置，每组 xyz。prior_var 在本帧 IMU 预测后、LiDAR 更新前取值。process_ms 是 steady_clock 测得的建图核心 process() 时长，含已启用的测量统计，不含排队、文件写入、DDS 发布和 RViz 渲染。
- imu.csv 保存节点收到的逐样本时间、缩放后的加速度（m/s²）和角速度（rad/s）。frames.csv 的 std_* 为同一扫描时间窗内各轴样本标准差，包含真实运动及振动。q_* 是本版预测使用的固定配置。姿态四元数顺序为 xyzw。
- RViz 在 odom 系画点云和轨迹，相机跟随 body。mapping_health 文字显示本帧指标，橙色箭头在 odom 下画出允许旋转重新调整后的最弱平移特征向量，显示长度固定 2 m，正负号任意。谱采用 5 m 参考长度，并除以有效点数和 LiDAR 权重。重复特征值附近单个方向可跳变。
- 传给 lio_node 的 diagnostics_directory 参数启用可选记录和同命名空间下的 mapping_health；常规启动时参数默认为空。新增 ROS 依赖为 visualization_msgs。部署行为回退可直接使用原 A2 launch；源码级回退需撤销本次可选观测、记录器、构建依赖和回放脚本并重编 fastlio2。
