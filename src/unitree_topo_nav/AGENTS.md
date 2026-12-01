# 当前目录的代理规则

适用 Skill：`.agents/skills/topo-route-navigation/SKILL.md`（从工作空间根查找）。

unitree_topo_nav 是当前自定义导航执行器，不是 Nav2。保持输出 /cmd_vel_nav 到 supervisor，任何自动任务不得直接发布给 bridge。

修改时遵守工作空间根 `AGENTS.md`，并更新 `docs/ai/issues/` 对应问题记录。
