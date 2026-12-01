# 当前目录的代理规则

适用 Skill：`.agents/skills/localizer-relocalization/SKILL.md`（从工作空间根查找）。

map->odom 仅 localizer 负责；重定位服务 6D 初值语义以真实服务字段为准；定位质量不达标时不能放开运动门。

修改时遵守工作空间根 `AGENTS.md`，并更新 `docs/ai/issues/` 对应问题记录。
