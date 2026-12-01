"""导航 goal 状态保护。"""
from typing import Optional


def goal_is_active(current_goal_handle: object, current_goal_node_name: Optional[str]) -> bool:
    """已有 action goal 或等待 action 回调的目标名时，认为导航 goal 正在运行。"""
    if current_goal_handle is not None:
        return True
    return bool((current_goal_node_name or "").strip())
