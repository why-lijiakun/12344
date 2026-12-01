# pgo

`pgo` 消费 FAST-LIO2 的机体系点云和里程计，提取关键帧，维护 GTSAM 位姿图，按模式执行位置、
Scan Context 或 NDT-Map-Code 回环候选搜索，并用 ICP 或多分辨率 NDT 验证回环约束。该包同时
提供地图保存和 2D PGM 生成服务。

## 启动

```bash
ros2 launch pgo pgo_g1.launch.py
ros2 launch pgo pgo_go2.launch.py
ros2 launch pgo pgo_a2.launch.py
```

三个 launch 分别加载 `config/pgo_g1.yaml`、`config/pgo_go2.yaml` 和
`config/pgo_a2.yaml`。也可以通过 `pgo_config_file` 选择 `pgo/config` 下的其他配置文件。
A2 launch 当前默认 `use_sim_time=false`，直接连接真实 MID360 时不再依赖 `/clock`；只有仿真或
回放明确提供仿真时钟时才传 `use_sim_time:=true`。

## 回环检测模式

PGO YAML 使用一个模式参数控制回环候选来源：

```yaml
loop_detection_mode: 3
```

| 值 | 行为 |
| --- | --- |
| `0` | 禁用回环候选搜索和 ICP 回环约束。关键帧、相邻里程计约束、普通位姿图更新和地图保存继续运行。 |
| `1` | 只使用原有全局位置估计，在 `loop_search_radius` 内搜索历史关键帧，再用 ICP 验证。适合漂移较小的小场景。 |
| `2` | NDT-Map-Code 回环模式：描述子生成候选和 yaw 初值，排除共享关键帧的子图，再执行双向多分辨率 NDT、连续多帧 SE(3) 统计一致性、完整 SE(3) 试优化和保守 Huber 回环因子。不使用绝对 xyz/z/yaw 拉回上限。 |
| `3` | 位置与 Scan Context 两路独立执行 ICP，并交叉比较通过目标。同一或相近目标优先接受；两路都通过但目标冲突时拒绝本轮。 |

旧 YAML 仍兼容 `enable_loop_closure`：`false` 映射为模式 `0`，`true` 映射为模式 `1`，启动时会
打印弃用警告。若两个字段同时存在，以 `loop_detection_mode` 为准。非法模式会拒绝启动。

模式 `2` 在 2026-11-03 切换为独立 NDT-Map-Code/NDT 链路。模式 `0/1/3` 继续走原实现；具体是否
启用模式 `2` 由各机器人 YAML 的 `loop_detection_mode` 决定。

该参数只从 PGO YAML 读取，没有额外的 launch、Web 或动态参数入口；修改后需要重启 PGO。

## 修改逻辑

原方案只按当前优化位置做半径搜索。大场景存在累计漂移时，即使机器人已经回到真实旧地点，当前
估计位置也可能与旧关键帧相差十几米，候选在 ICP 之前就被 `loop_search_radius` 漏掉。

模式 `3` 增加的是候选召回路径，不替换现有 PGO、关键帧或 ICP：

```text
FAST-LIO2 /fastlio2/body_cloud + /fastlio2/lio_odom
  -> 原有 PGO 关键帧 KeyPoseWithCloud
  -> 直接用该关键帧 body_cloud 生成 Scan Context
  -> ring key 预筛历史关键帧；每25个关键帧做一次全历史兜底比较
  -> 按 sector cosine 旋转匹配并按历史段聚类，得到候选和 yaw hint
  -> 模式3与位置候选分别执行原有 PCL ICP
  -> 模式3比较两路通过目标是否为同一或相近历史子图
  -> 只有 ICP 收敛且 fitness <= loop_score_tresh 才写入 GTSAM 回环因子
```

实现直接复用每个 PGO 关键帧已有的 `KeyPoseWithCloud::body_cloud`，它来自 FAST-LIO2 去畸变后的
`/fastlio2/body_cloud`。第一版不再累积相邻关键帧，也不新建独立 Scan Context 关键帧，避免额外的
缓存、同步和调参。描述子仍只由单个关键帧生成：起点关键帧只有一帧可用，如果查询描述子改成固定
5 帧累计，会让“起点单帧参考”和“终点5帧查询”不对称，反而可能损害最终返回起点时的召回。

模式 `3` 先沿位置候选执行 ICP，找到首个通过项后仍会继续验证 Scan Context 候选，位置结果不再
提前结束本轮。两路都通过时，目标 ID 差不超过 `loop_submap_half_range`，或两个目标优化位姿距离
不超过 `loop_search_radius`，视为同一局部子图；如果所有通过目标都不满足这两个条件，本轮记录
`source_disagreement` 并拒绝，不写回环因子，也不启动冷却时间。

只有一条路径通过 ICP 时仍允许回环。位置路径通过后直接比较当前描述子与该位置目标描述子，不经过
ring-key top-K 预筛，交叉阈值为 `min(2 * scan_context_distance_threshold, 1.0)`，默认 `0.30`。
Scan Context 路径通过后会反向检查其目标是否与任一原始位置候选相同或相近。交叉结果只作证据，
不会替代 ICP，也不会把 `loop_score_tresh` 放宽到两倍。

内部固定使用 `20 rings x 60 sectors`。描述子距离采用标准的逐 sector cosine 平均：旋转枚举时，
只统计参考和查询两侧都非空的 sector，并要求至少 3 个共同有效 sector。相比整张矩阵一次 cosine，
该方法对当前帧遮挡或只有部分视野更稳健，但稀疏场景的区分度可能下降，因此最终仍必须通过 ICP。

常规搜索先按 ring key 取最多 200 个历史关键帧，再做完整描述子比较；每逢关键帧 ID 为 25 的倍数，
会跳过 top-K 截断，对全部时间和 ID 间隔合格的历史描述子做一次穷举兜底。通过描述子阈值的结果按
关键帧 ID 聚类：与已选目标相差不超过 16 帧的候选视为同一历史子图，最终最多返回 5 个不同历史段。
这避免同一段连续关键帧占满 5 个名额，使其他可能的真实地点没有机会进入 ICP。这些内部策略不暴露
到 YAML，减少实机调参项。

ICP 仍先使用当前单个关键帧作为 source，与原逻辑一致。若该次 ICP 未通过，则自动以“当前关键帧
+ 前 4 个关键帧”的 5 帧 source 子图重试同一逻辑候选；只有聚合结果通过，或聚合结果虽拒绝但
收敛分数优于单帧结果时，才替换诊断结果和最终变换。这样处理返回旧地点时当前单帧被动态物体、
近距离遮挡或视角裁切影响的问题，同时避免每个候选无条件执行两次 ICP。

两类候选在 ICP 前还必须满足时间差大于 `loop_time_tresh`、关键帧 ID 差大于
`loop_submap_half_range`。后者用于排除 `996->995`、`3801->3797` 一类相邻关键帧伪回环。

## 模式 2：NDT-Map-Code 候选与多分辨率 NDT

模式 `2` 当前不使用 Scan Context、BTC、位置半径候选、楼梯斜率门控或绝对高度门控。每个
关键帧仍正常写入位姿图和地图，并构建“当前帧 + 前 4 个关键帧”的局部子图。历史 target
使用候选帧前后 `loop_submap_half_range` 的子图；候选 ID 差必须大于
`loop_submap_half_range + 4`，保证 source/target 不共享任何关键帧。

候选阶段把局部子图划分为 NDT 体素，使用体素协方差的特征值几何类别、熵以及体素的
range/bearing/height 位置生成 NDT-Map-Code 描述子。先用几何 key 粗排历史描述子，再对候选做扇区
循环移位比较，得到描述子距离和 yaw 初值，最多返回 5 个不同历史区域。该阶段只负责地点召回和
yaw 初值，不直接向位姿图写约束。

几何验证使用当前 5 帧局部子图作为 source、候选附近历史子图作为 target，以
NDT-Map-Code yaw 构造初值，按 `ndt_resolutions` 从粗到细运行正向 NDT。正向通过后再从原始
反向初值运行 target -> source NDT，检查正反变换的闭合残差。PCL NDT fitness 具有目标体素
方向非对称性，因此反向 fitness 用于不确定度与诊断，接受条件是反向收敛且正反 SE(3) 闭合
通过，不强求正反 fitness 数值相等。

通过双向 NDT 后，必须连续 `loop_confirm_keyframes` 个关键帧命中同一历史区域，且各帧估计的
全局 SE(3) 修正必须相互一致。实现比较相邻修正的循环残差；全局累计漂移会被抵消，因此没有
“最多只能拉回几米/几度”的限制。平移/旋转不确定度由 NDT fitness、最细 NDT 分辨率和子图有效尺度
估计，使用 6 自由度 99% 卡方一致性检验，不新增绝对米数或角度参数。

连续确认完成后，临时全图试优化会比较每条优化后相邻约束与 LIO 原始相对 SE(3)，同时检查
平移向量、z 增量和旋转形变，不限制整张图的刚体修正。通过后才把回环写入 iSAM2；回环因子的
平移/旋转方差分开估计，放大 3 倍标准差后再套 Huber，避免单条回环过度支配全图。

模式 `2` 参数如下：

```yaml
ndtmc_voxel_resolution: 1.0        # 描述子NDT体素大小，单位m
ndtmc_distance_threshold: 0.20     # 描述子距离上限，越小越严格
ndt_resolutions: [2.0, 1.0, 0.5]  # 多分辨率NDT，必须从粗到细严格递减
ndt_fitness_threshold: 0.20        # 最细一级NDT fitness上限，越小越严格
loop_confirm_keyframes: 4          # 同区域且SE(3)修正连续一致的关键帧数
```

`loop_score_tresh` 只用于模式 `1/3` 的 ICP，不控制模式 `2` 的 NDT；模式 `2` 使用独立的
`ndt_fitness_threshold`。原 BTC 参数和 `min_overlap_ratio` 已从代码及三份机器人 YAML 删除。
NDT-Map-Code 与 Scan Context 共用现有 `scan_context_max_radius` 作为描述子最大水平半径；模式 `2`
只使用这个范围值，不读取 `scan_context_distance_threshold`。
这些初始阈值只通过合成点云回归测试，仍须结合真实多楼层日志标定候选召回率、NDT fitness 和误回环。

## Scan Context 参数

以下 Scan Context 参数只供模式 `3` 使用，模式 `2` 不读取它们进行候选生成：

```yaml
scan_context_max_radius: 40.0
scan_context_distance_threshold: 0.15
```

- `scan_context_max_radius`：模式 `2` NDT-Map-Code 与模式 `3` Scan Context 共用的水平最大半径，
  单位米。MID360 室内先保持 `40.0`。
- `scan_context_distance_threshold`：描述子候选阈值，越小越严格。候选仍必须通过 ICP。

已有参数继续负责最终几何验证：

- `loop_time_tresh`：排除时间上过近的历史关键帧，两种候选共用。
- `loop_score_tresh`：模式 `1/3` 的 ICP fitness 接受门限，模式 `2` 不读取该值做 NDT 判定。
- `loop_submap_half_range`、`submap_resolution`：控制历史回环子图范围和点云降采样分辨率。
- `min_loop_detect_duration`：控制已接受回环后的最小再次检测间隔。

`scan_context_distance_threshold` 和 `loop_score_tresh` 虽然都可能配置为 `0.15`，含义不同：前者是
描述子距离，后者是 ICP fitness。两者都是越小越严格，不能互相替代。

初次现场测试不要同时修改多个参数。若出现错误地点候选或误闭环，先把
`scan_context_distance_threshold` 从 `0.15` 逐步降低到 `0.12` 或 `0.10`；不要先放宽
`loop_score_tresh`。若始终没有 Scan Context 候选，再结合日志小幅提高描述子阈值。

## 日志判读

启动时应看到：

```text
[Config] loop_detection_mode=3 (0=off, 1=position, 2=indoor_robust, 3=hybrid).
[Config] Scan Context uses existing keyframe body_cloud: ...
         primary_threshold=0.150, hybrid_cross_threshold=0.300,
         icp_threshold=0.150.
```

模式 `2` 使用独立日志：

```text
[Mode2Loop] HOLD/ACCEPT current=... target=... ndtmc_cells=...
  ndtmc_eligible=... overlap_rejected=... ndtmc_indexed=... ndtmc_compared=...
  ndtmc_candidates=... ndtmc_best_distance=... ndtmc_raw_best=...
  raw_best_id=... raw_best_rank=... ndtmc_yaw=...
  timing_ms(desc/search/geometry/trial)=.../.../.../...
  best_ndt=... confirm=.../4 confirm_consistent=...
  confirm_dt=... confirm_dr_deg=... confirm_chi2=...
  trial=... trial_max_dt=... trial_max_dr_deg=... trial_max_chi2=...
  reason=... attempts=...
```

其中 `n` 类型 attempt 表示 NDT-Map-Code 候选；attempt 的 `levels=.../.../...` 是各级 NDT fitness，
`ndtmc_yaw` 是描述子给出的 NDT 初始航向。attempt 中的 `reverse_levels/reverse_ndt`、
`bidir_dt/bidir_dr_deg/bidir_chi2` 分别表示反向 NDT 和正反闭合残差。`timing_ms` 依次记录描述子
生成、候选检索、双向多分辨率 NDT 和全局试优化耗时。
`trial_max_*` 是试优化后最大相邻 LIO 约束形变；它检查局部轨迹是否被破坏，不要求单条回环在一次临时优化中完成全部累计漂移修正。

- `ndtmc_eligible`：通过时间和关键帧间隔检查的历史帧数。
- `overlap_rejected`：因 source/target 共享关键帧而在描述子检索前排除的数量。
- `ndtmc_indexed`：其中实际具有可用 NDT-Map-Code 描述子的历史帧数。
- `ndtmc_compared`：经过几何 key 粗排后，真正执行完整描述子比较的数量；当前内部上限通常为 80。
- `ndtmc_raw_best/raw_best_id/raw_best_rank`：应用 `ndtmc_distance_threshold` 前的最小描述子距离、
  历史帧 ID 和它在几何粗排池中的一基排名。即使候选数为 0，这组值也能显示最接近阈值的结果。
- `ndtmc_best_distance`：已经通过阈值的最佳候选距离；没有候选时仍为 `inf`。

`waiting_consecutive_keyframes` 表示几何已经通过、正在等待连续关键帧确认，
`trial_graph_deformation` 表示试优化发现全局图形变不安全。

模式 `2` 常见拒绝原因：

- `ndtmc_descriptor_empty`：局部子图无法形成有效 NDT-Map-Code 描述子。
- `ndtmc_distance_threshold`：存在合格历史帧，但没有描述子距离通过候选阈值。
- `ndt_not_converged_or_fitness`：候选已产生，但至少一级 NDT 未收敛或最终 fitness 超阈值。
- `ndt_bidirectional_inconsistent`：正向 NDT 通过，但反向未收敛或正反 SE(3) 不能统计闭合。
- `waiting_consecutive_keyframes`：本帧 NDT 已通过，尚未达到连续确认帧数。
- `loop_transform_consistency_reset`：仍命中同一历史区域，但当前修正与上一帧的 SE(3) 循环残差不一致，连续计数从当前帧重新开始。
- `trial_graph_deformation`：连续确认已通过，但试优化发现异常图形变。

回环搜索未接受时会按关键帧周期或实际 ICP 活动打印：

```text
[Loop] REJECT reason=... current=... position_candidates=... scan_candidates=...
       scan_eligible=... scan_compared=... scan_threshold_matches=...
       scan_clustered=... exhaustive=... icp_attempts=... icp_alignments=...
       best_scan_id=... best_scan_distance=... attempts=[...].
```

- `scan_eligible`：通过时间差和关键帧 ID 间隔检查、可参与 Scan Context 的历史描述子总数。
- `scan_compared`：本轮真正执行完整描述子比较的数量；常规最多 200，`exhaustive=true` 时应等于
  `scan_eligible`。
- `scan_threshold_matches`：完整描述子距离通过 `scan_context_distance_threshold` 的原始数量。
- `scan_clustered` / `scan_candidates`：按 16 帧历史段去重后，实际进入候选合并的数量，最多 5。
- `icp_attempts`：尝试的逻辑候选数；`icp_alignments`：真实 PCL ICP 执行次数。若单帧失败后触发
  5 帧 source 重试，后者会大于前者。
- `scan_candidates>0` 且 `icp_attempts>0`：已经跨位置漂移召回候选，正在由 ICP 做最终验证。
- `attempts` 中 `p` 表示位置候选，`s` 表示 Scan Context 候选；包含 rank、target ID、ID/时间/位姿
  间隔、Scan Context 距离、yaw、单帧 ICP 结果、是否重试/采用聚合 source、最终 ICP 和
  pass/reject。
- `best_icp_score=-1`：候选 ICP 没有得到有限且收敛的 fitness。
- `best_icp_score` 有值但未接受：ICP 收敛，但得分高于 `loop_score_tresh`。

`reason` 用于定位拒绝阶段：

- `no_eligible_history`：没有满足时间差和 ID 间隔的历史关键帧。
- `descriptor_threshold`：已比较全部合格历史，但没有描述子通过阈值。
- `prefilter_or_descriptor_threshold`：常规 top-200 内没有通过项，真实目标可能在预筛之外，也可能确实
  未通过描述子阈值；等待最近一次 `exhaustive=true` 日志可进一步区分。
- `no_candidates` / `candidate_not_attempted`：候选为空或仲裁流程没有实际执行候选。
- `icp_not_converged` / `icp_score`：ICP 未收敛，或收敛但 fitness 超阈值。
- `arbitration_no_accept`：存在通过 ICP 的尝试，但最终仲裁未接受；双源冲突会单独记录
  `source_disagreement`。

普通拒绝在每 25 个关键帧输出一次，或本轮实际执行过 ICP 时立即输出；冷却跳过也每 25 个关键帧
输出一次。重要拒绝证据不再依赖 ROS clock throttle，因此真实 MID360 没有 `/clock` 时也不会长期
看不到搜索诊断。

接受回环时会打印：

```text
[Loop] ACCEPT decision=hybrid_agree current=... target=... icp_score=...
```

- `position_only`：只有位置 ICP 通过，Scan Context 没有提供交叉支持。
- `position_cross_supported`：只有位置 ICP 通过，指定目标描述子通过默认 `0.30` 交叉阈值。
- `scan_context_only`：只有 Scan Context ICP 通过；大累计漂移时这是预期结果。
- `hybrid_agree`：两条路径均通过 ICP，且命中同一或相近历史子图。
- `source_disagreement`：两条路径均通过 ICP，但所有通过目标均冲突，本轮拒绝且不进入冷却。

## MID360 无 rosbag 实机验证

本验证不要求 rosbag，也不需要录制 Livox `CustomMsg`。只启动驱动、FAST-LIO2、PGO 和 RViz，使用
遥控或人工搬运完成路线；不要启动拓扑导航、safety supervisor 或速度 bridge。

1. 构建并加载当前代码：

```bash
cd /home/lsu/lsu_ws/fastlio_nav2_unitree_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select pgo --symlink-install
source install/setup.bash
```

2. 确认目标机器对应的 `pgo_a2/g1/go2.yaml` 使用模式 `3`，先保持默认描述子参数：

```yaml
loop_detection_mode: 3
scan_context_max_radius: 40.0
scan_context_distance_threshold: 0.15
```

3. 按机器人型号启动。launch 默认同时启动对应 FAST-LIO2；如果驱动需要独立启动，先按机器现有
流程启动 MID360 驱动：

```bash
ros2 launch pgo pgo_g1.launch.py
# 或
ros2 launch pgo pgo_go2.launch.py
# 或 A2 实机
ros2 launch pgo pgo_a2.launch.py
```

4. 另开终端确认 PGO 的两个输入持续更新：

```bash
source /opt/ros/humble/setup.bash
source /home/lsu/lsu_ws/fastlio_nav2_unitree_ws/install/setup.bash
ros2 topic hz /fastlio2/body_cloud
ros2 topic hz /fastlio2/lio_odom
```

5. 用遥控低速走一条足够长的闭合路线。建议先离开起点 50～100 m，经过若干转弯后从不同朝向
回到起点附近并停留 10～20 秒，使累计漂移有机会超过 `loop_search_radius=2.0m`。不要只在起点附近
小范围绕圈，否则无法证明 Scan Context 解决了位置候选漏检。

6. 观察终端日志。大漂移时的目标证据是返回旧地点出现 `position_candidates=0`、
`scan_candidates>0`，随后出现 `[Loop] ACCEPT decision=scan_context_only ...`；小漂移时可能出现
`decision=hybrid_agree`。RViz 中检查 `/pgo/loop_markers` 的绿色回环连线、
`/fastlio2/lio_path` 以及地图是否向正确方向收敛，不能只看一条 ACCEPT 日志。

7. 模式 `2` 应单独按“平层闭环、连续上楼、中间平台、进入新楼层平地、重复楼梯间”完整路线验证，
重点检查 NDT-Map-Code 是否能召回真实旧地点、多分辨率 NDT 是否拒绝相似楼层，以及当前没有跨楼层
约束时是否出现误闭环；
模式 `1/3` 可继续用来对照原位置/混合候选行为。

现场应记录启动配置、ACCEPT 前后的完整 `[Loop]` 日志、RViz 截图、是否连接到正确旧地点，以及地图
是否出现错误拉扯或跳变。真实 MID360 通过前，不把合成测试结果当作实机验收。

## 上游参考

- Scan Context 官方实现与论文代码：<https://github.com/gisbi-kim/scancontext_tro>
- NDT-Map-Code 论文作者参考实现：<https://github.com/SlamCabbage/NDTMC>
- Scan Context 与 LIO-SAM 的双候选示例：<https://github.com/gisbi-kim/SC-LIO-SAM>
- Scan Context 与 FAST-LIO2 的开源集成参考：<https://github.com/gisbi-kim/FAST_LIO_SLAM>

当前 `pgo` 的 Scan Context 与 NDT-Map-Code 核心均按公开论文结构独立编写，并复用本项目现有
PCL/Eigen 依赖，没有复制 NDTMC 官方 GPL-3.0 源码。上游仓库只用于核对论文结构和算法语义，避免
将 GPL 实现直接混入当前包。

## 服务

```text
/pgo/save_maps
/pgo/generate_pgm
```

`/pgo/save_maps` 保存当前关键帧和全局地图；`/pgo/generate_pgm` 可从已有 PCD 单独生成 2D 地图。

## 自动化测试

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select pgo --cmake-args -DBUILD_TESTING=ON
build/pgo/test_loop_closure_policy
build/pgo/test_scan_context
build/pgo/test_mode_two_support
build/pgo/test_scan_context_loop_integration
```

当前聚焦测试覆盖模式策略、Scan Context 原路径、NDT-Map-Code 旋转地点召回与 yaw 初值、三级 NDT、
无绝对拉回上限的 SE(3) 修正一致性、错误 24° 连续修正拒绝、真实平移漂移返回序列的 4 帧确认，
以及模式 `1/3` 的 ICP/Scan Context 双路仲裁回归。
这些测试只验证算法链路，不替代 MID360 现场点云、动态物体、重复结构和真实漂移条件下的验收。
