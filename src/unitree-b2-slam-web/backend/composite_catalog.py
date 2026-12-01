"""复合拓扑目录持久化。"""
import json
import re
import shutil
from pathlib import Path
from typing import List, Optional

from composite_topology import build_composite_topology, source_signature
from map_catalog import MapCatalog
from models import CompositeTopology, CompositeTopologyCreate, TopologyMap


_SAFE_NAME = re.compile(r"^[A-Za-z0-9_.-]+$")


class CompositeTopologyCatalog:
    def __init__(self, project_root: Path, map_catalog: MapCatalog, root: Optional[Path] = None):
        self.project_root = Path(project_root).resolve()
        self.map_catalog = map_catalog
        self.root = Path(root or (self.project_root / "composite_topologies")).resolve()

    def _safe_name(self, name: str) -> str:
        value = str(name).strip()
        if not value or not _SAFE_NAME.fullmatch(value):
            raise ValueError("composite topology name can only contain letters, numbers, underscore, dash and dot")
        return value

    def _path(self, name: str) -> Path:
        safe = self._safe_name(name)
        return self.root / safe / "topology.json"

    def save(self, request: CompositeTopologyCreate) -> CompositeTopology:
        info1 = self.map_catalog.get_map(request.map1_name)
        info2 = self.map_catalog.get_map(request.map2_name)
        if not info1["topology_path"] or not info2["topology_path"]:
            raise ValueError("Both source maps must have topology.json")
        topo1 = TopologyMap(**json.loads(Path(info1["topology_path"]).read_text(encoding="utf-8")))
        topo2 = TopologyMap(**json.loads(Path(info2["topology_path"]).read_text(encoding="utf-8")))
        topology = build_composite_topology(
            self._safe_name(request.name), info1, topo1, request.map1_anchor_node,
            info2, topo2, request.map2_anchor_node,
        )
        path = self._path(topology.name)
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = topology.model_dump(exclude_none=True) if hasattr(topology, "model_dump") else topology.dict(exclude_none=True)
        path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        return topology

    def get(self, name: str) -> CompositeTopology:
        path = self._path(name)
        if not path.is_file():
            raise FileNotFoundError(f"Composite topology not found: {name}")
        return CompositeTopology(**json.loads(path.read_text(encoding="utf-8")))

    def is_stale(self, topology: CompositeTopology) -> bool:
        for entry in topology.maps:
            try:
                current = self.map_catalog.get_map(entry.map_name)
            except (FileNotFoundError, ValueError):
                return True
            pcd = Path(entry.pcd_path)
            topo = Path(entry.topology_path)
            expected_pcd = Path(str(current["pcd_path"])).resolve()
            expected_topology = Path(str(current["dir"])).resolve() / "topology.json"
            if pcd.resolve() != expected_pcd or topo.resolve() != expected_topology:
                return True
            if not pcd.is_file() or not topo.is_file():
                return True
            if source_signature(pcd, topo) != entry.source_signature:
                return True
        return False

    def list(self) -> List[dict]:
        self.root.mkdir(parents=True, exist_ok=True)
        result = []
        for path in sorted(self.root.glob("*/topology.json"), key=lambda item: item.parent.name):
            try:
                topology = CompositeTopology(**json.loads(path.read_text(encoding="utf-8")))
                result.append({
                    "name": topology.name,
                    "path": str(path),
                    "map_names": [entry.map_name for entry in topology.maps],
                    "node_count": len(topology.nodes),
                    "edge_count": len(topology.edges),
                    "stale": self.is_stale(topology),
                    "modified_at": path.stat().st_mtime,
                })
            except Exception:
                continue
        return result

    def delete(self, name: str) -> None:
        path = self._path(name)
        directory = path.parent
        if not directory.is_dir():
            raise FileNotFoundError(f"Composite topology not found: {name}")
        shutil.rmtree(directory)
