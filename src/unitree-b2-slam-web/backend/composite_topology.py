"""复合拓扑的 6D 坐标变换、生成、校验和全局规划。"""
from __future__ import annotations

import hashlib
import heapq
import json
import math
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Tuple

from models import (
    CompositeEdge,
    CompositeMapEntry,
    CompositePose,
    CompositeSwitchPoint,
    CompositeTopology,
    Edge,
    Node,
    TopologyMap,
)


Matrix4 = List[List[float]]


def _rotation_matrix(roll: float, pitch: float, yaw: float) -> List[List[float]]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def pose_matrix(pose: CompositePose | Node) -> Matrix4:
    rotation = _rotation_matrix(pose.roll, pose.pitch, pose.yaw)
    matrix = [
        [rotation[0][0], rotation[0][1], rotation[0][2], pose.x],
        [rotation[1][0], rotation[1][1], rotation[1][2], pose.y],
        [rotation[2][0], rotation[2][1], rotation[2][2], pose.z],
        [0.0, 0.0, 0.0, 1.0],
    ]
    return matrix


def matrix_pose(matrix: Matrix4) -> CompositePose:
    pitch = math.asin(max(-1.0, min(1.0, -matrix[2][0])))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(matrix[2][1], matrix[2][2])
        yaw = math.atan2(matrix[1][0], matrix[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-matrix[0][1], matrix[1][1])
    return CompositePose(
        x=matrix[0][3],
        y=matrix[1][3],
        z=matrix[2][3],
        roll=roll,
        pitch=pitch,
        yaw=yaw,
    )


def multiply_matrices(left: Matrix4, right: Matrix4) -> Matrix4:
    return [
        [sum(left[row][index] * right[index][column] for index in range(4)) for column in range(4)]
        for row in range(4)
    ]


def inverse_rigid_transform(matrix: Matrix4) -> Matrix4:
    rotation_t = [[matrix[column][row] for column in range(3)] for row in range(3)]
    translation = [matrix[0][3], matrix[1][3], matrix[2][3]]
    inverse_translation = [
        -sum(rotation_t[row][column] * translation[column] for column in range(3))
        for row in range(3)
    ]
    return [
        [rotation_t[0][0], rotation_t[0][1], rotation_t[0][2], inverse_translation[0]],
        [rotation_t[1][0], rotation_t[1][1], rotation_t[1][2], inverse_translation[1]],
        [rotation_t[2][0], rotation_t[2][1], rotation_t[2][2], inverse_translation[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def relative_map_transform(reference_anchor: Node, secondary_anchor: Node) -> CompositePose:
    return matrix_pose(multiply_matrices(
        pose_matrix(reference_anchor), inverse_rigid_transform(pose_matrix(secondary_anchor))))


def transform_pose(transform: CompositePose, pose: Node | CompositePose) -> CompositePose:
    return matrix_pose(multiply_matrices(pose_matrix(transform), pose_matrix(pose)))


def inverse_transform_pose(transform: CompositePose, pose: Node | CompositePose) -> CompositePose:
    return matrix_pose(multiply_matrices(inverse_rigid_transform(pose_matrix(transform)), pose_matrix(pose)))


def source_signature(pcd_path: Path, topology_path: Path) -> str:
    digest = hashlib.sha256()
    for path in (pcd_path, topology_path):
        stat = path.stat()
        digest.update(str(path.resolve()).encode("utf-8"))
        digest.update(str(stat.st_size).encode("ascii"))
        digest.update(str(stat.st_mtime_ns).encode("ascii"))
    return digest.hexdigest()


def _node_name(name: str, map_id: str) -> str:
    return f"{name}_{map_id}"


def _copy_edge(edge: Edge, map_id: str) -> CompositeEdge:
    return CompositeEdge(
        name=_node_name(edge.name, map_id),
        start_node=_node_name(edge.start_node, map_id),
        end_node=_node_name(edge.end_node, map_id),
        length=edge.length,
        speed=edge.speed,
        weight=edge.weight if edge.weight is not None else edge.length,
        bidirectional=edge.bidirectional,
        obstacle_policy=edge.obstacle_policy,
        gait=edge.gait,
        edge_type="topology",
        source_map=map_id,
    )


def build_composite_topology(
    name: str,
    map1_info: dict,
    map1_topology: TopologyMap,
    map1_anchor_name: str,
    map2_info: dict,
    map2_topology: TopologyMap,
    map2_anchor_name: str,
) -> CompositeTopology:
    if map1_info["name"] == map2_info["name"]:
        raise ValueError("Composite topology requires two different maps")
    map1_nodes = {node.name: node for node in map1_topology.nodes}
    map2_nodes = {node.name: node for node in map2_topology.nodes}
    if map1_anchor_name not in map1_nodes or map2_anchor_name not in map2_nodes:
        raise ValueError("Selected common point is missing from source topology")

    identity = CompositePose()
    map2_transform = relative_map_transform(map1_nodes[map1_anchor_name], map2_nodes[map2_anchor_name])
    maps = [
        CompositeMapEntry(
            id="map1",
            map_name=map1_info["name"],
            map_dir=map1_info["dir"],
            pcd_path=map1_info["pcd_path"],
            topology_path=map1_info["topology_path"] or str(Path(map1_info["dir"]) / "topology.json"),
            transform_to_reference=identity,
            source_signature=source_signature(
                Path(map1_info["pcd_path"]), Path(map1_info["topology_path"])
            ),
        ),
        CompositeMapEntry(
            id="map2",
            map_name=map2_info["name"],
            map_dir=map2_info["dir"],
            pcd_path=map2_info["pcd_path"],
            topology_path=map2_info["topology_path"] or str(Path(map2_info["dir"]) / "topology.json"),
            transform_to_reference=map2_transform,
            source_signature=source_signature(
                Path(map2_info["pcd_path"]), Path(map2_info["topology_path"])
            ),
        ),
    ]

    nodes: List[Node] = []
    for map_id, topology, transform in (
        ("map1", map1_topology, identity),
        ("map2", map2_topology, map2_transform),
    ):
        for source in topology.nodes:
            pose = transform_pose(transform, source)
            node = Node(
                name=_node_name(source.name, map_id),
                x=pose.x,
                y=pose.y,
                z=pose.z,
                roll=pose.roll,
                pitch=pose.pitch,
                yaw=pose.yaw,
            )
            node.source_map = map_id
            node.source_node = source.name
            node.is_common_point = (
                map_id == "map1" and source.name == map1_anchor_name
            ) or (
                map_id == "map2" and source.name == map2_anchor_name
            )
            node.requires_map_switch = node.is_common_point
            node.switch_point_id = "switch_001" if node.is_common_point else None
            nodes.append(node)

    edges = [_copy_edge(edge, "map1") for edge in map1_topology.edges]
    edges.extend(_copy_edge(edge, "map2") for edge in map2_topology.edges)
    switch_edge = CompositeEdge(
        name="switch_001",
        start_node=_node_name(map1_anchor_name, "map1"),
        end_node=_node_name(map2_anchor_name, "map2"),
        length=0.0,
        speed=0.0,
        weight=0.0,
        bidirectional=True,
        obstacle_policy="map_switch",
        gait="none",
        edge_type="map_switch",
        source_map=None,
        switch_point_id="switch_001",
    )
    edges.append(switch_edge)

    return CompositeTopology(
        schema_version=1,
        name=name,
        reference_map="map1",
        maps=maps,
        switch_points=[
            CompositeSwitchPoint(
                id="switch_001",
                type="map_switch",
                map1_node=switch_edge.start_node,
                map2_node=switch_edge.end_node,
                map1_source_node=map1_anchor_name,
                map2_source_node=map2_anchor_name,
                bidirectional=True,
            )
        ],
        nodes=nodes,
        edges=edges,
        metadata={"generated_at": datetime.now().isoformat()},
    )


def plan_composite_path(topology: CompositeTopology, start_node: str, target_node: str) -> List[str]:
    node_names = {node.name for node in topology.nodes}
    if start_node not in node_names or target_node not in node_names:
        raise ValueError("Composite start or target node does not exist")
    adjacency: Dict[str, List[Tuple[str, float]]] = {name: [] for name in node_names}
    for edge in topology.edges:
        weight = max(0.0, float(edge.weight if edge.weight is not None else edge.length))
        adjacency.setdefault(edge.start_node, []).append((edge.end_node, weight))
        if edge.bidirectional:
            adjacency.setdefault(edge.end_node, []).append((edge.start_node, weight))

    distances = {start_node: 0.0}
    previous: Dict[str, str] = {}
    queue = [(0.0, start_node)]
    while queue:
        distance, node = heapq.heappop(queue)
        if distance != distances.get(node):
            continue
        if node == target_node:
            break
        for neighbor, weight in adjacency.get(node, []):
            candidate = distance + weight
            if candidate < distances.get(neighbor, math.inf):
                distances[neighbor] = candidate
                previous[neighbor] = node
                heapq.heappush(queue, (candidate, neighbor))
    if target_node not in distances:
        raise ValueError(f"No composite path from {start_node} to {target_node}")

    path = [target_node]
    while path[-1] != start_node:
        path.append(previous[path[-1]])
    path.reverse()
    return path


def map_for_node(topology: CompositeTopology, node_name: str) -> CompositeMapEntry:
    node = next((item for item in topology.nodes if item.name == node_name), None)
    if node is None or not node.source_map:
        raise ValueError(f"Composite node has no source map: {node_name}")
    return next(item for item in topology.maps if item.id == node.source_map)


def source_node_name(topology: CompositeTopology, node_name: str) -> str:
    node = next((item for item in topology.nodes if item.name == node_name), None)
    if node is None or not node.source_node:
        raise ValueError(f"Composite node has no source node: {node_name}")
    return node.source_node


def source_pose_for_reference_pose(map_entry: CompositeMapEntry, pose: CompositePose | Node) -> CompositePose:
    return inverse_transform_pose(map_entry.transform_to_reference, pose)


@dataclass
class SwitchArrivalResidual:
    local_x: float
    local_y: float
    yaw: float
    distance_xy: float


def switch_target_anchor_pose(
    topology: CompositeTopology,
    target_node_name: str,
) -> CompositePose:
    """Return the target map's recorded common point in target-map coordinates."""
    nodes = {node.name: node for node in topology.nodes}
    target_node = nodes.get(target_node_name)
    if target_node is None:
        raise ValueError("Composite switch target node is missing")

    target_entry = map_for_node(topology, target_node_name)
    return source_pose_for_reference_pose(target_entry, target_node)


def switch_arrival_residual(
    topology: CompositeTopology,
    source_node_name: str,
    current_source_pose: CompositePose,
) -> SwitchArrivalResidual:
    """Return the planar parking residual in the source map's body frame."""
    nodes = {node.name: node for node in topology.nodes}
    source_node = nodes.get(source_node_name)
    if source_node is None:
        raise ValueError("Composite switch source node is missing")

    source_entry = map_for_node(topology, source_node_name)
    source_anchor = source_pose_for_reference_pose(source_entry, source_node)
    map_dx = current_source_pose.x - source_anchor.x
    map_dy = current_source_pose.y - source_anchor.y
    source_cos = math.cos(source_anchor.yaw)
    source_sin = math.sin(source_anchor.yaw)
    local_dx = source_cos * map_dx + source_sin * map_dy
    local_dy = -source_sin * map_dx + source_cos * map_dy
    yaw_residual = math.atan2(
        math.sin(current_source_pose.yaw - source_anchor.yaw),
        math.cos(current_source_pose.yaw - source_anchor.yaw),
    )

    return SwitchArrivalResidual(
        local_x=local_dx,
        local_y=local_dy,
        yaw=yaw_residual,
        distance_xy=math.hypot(local_dx, local_dy),
    )
