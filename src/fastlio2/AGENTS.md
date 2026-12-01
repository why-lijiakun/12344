# 当前目录的代理规则

适用 Skill：`.agents/skills/fastlio-diagnostics/SKILL.md`（从工作空间根查找）。

不得把 imu_acc_scale 设为 9.7913，除非先确认输入 IMU 加速度以 g 为单位；r_il/t_il 与 body->lidar 外参是不同概念。检查点到平面右扰动雅可比和相应单测；不用盲改点云时间戳。

修改时遵守工作空间根 `AGENTS.md`，并更新 `docs/ai/issues/` 对应问题记录。
