"""拓扑几何约束。"""
import math
from dataclasses import dataclass
from typing import Iterable, Optional

from models import Node


@dataclass(frozen=True)
class NodeDistance:
    nearest_node: str
    distance: float


@dataclass(frozen=True)
class WaypointSpacingResult:
    valid: bool
    nearest_node: Optional[str]
    distance: Optional[float]
    min_distance: float


def _distance(node: Node, x: float, y: float, z: float) -> float:
    return math.sqrt((node.x - x) ** 2 + (node.y - y) ** 2 + (node.z - z) ** 2)


def nearest_node_distance(nodes: Iterable[Node], x: float, y: float, z: float) -> Optional[NodeDistance]:
    nearest: Optional[NodeDistance] = None
    for node in nodes:
        distance = _distance(node, x, y, z)
        if nearest is None or distance < nearest.distance:
            nearest = NodeDistance(nearest_node=node.name, distance=distance)
    return nearest


def validate_min_waypoint_distance(
    nodes: Iterable[Node],
    x: float,
    y: float,
    z: float,
    min_distance: float = 1.0,
) -> WaypointSpacingResult:
    nearest = nearest_node_distance(nodes, x, y, z)
    if nearest is None:
        return WaypointSpacingResult(True, None, None, min_distance)
    return WaypointSpacingResult(
        valid=nearest.distance >= min_distance,
        nearest_node=nearest.nearest_node,
        distance=nearest.distance,
        min_distance=min_distance,
    )
