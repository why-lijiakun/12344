import json
import tempfile
import unittest
from pathlib import Path

from composite_catalog import CompositeTopologyCatalog
from map_catalog import MapCatalog
from models import CompositeTopologyCreate


def write_map(root: Path, name: str, anchor: str) -> None:
    directory = root / name
    directory.mkdir(parents=True)
    (directory / "pgo_global_map.pcd").write_text("pcd", encoding="utf-8")
    topology = {
        "map_name": name,
        "nodes": [{"name": anchor, "x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0}],
        "edges": [],
        "tasks": [],
    }
    (directory / "topology.json").write_text(json.dumps(topology), encoding="utf-8")


class CompositeCatalogTest(unittest.TestCase):
    def test_saves_lists_loads_and_detects_stale_sources(self):
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            maps = project / "maps"
            write_map(maps, "a", "anchor_a")
            write_map(maps, "b", "anchor_b")
            map_catalog = MapCatalog(project_root=project, map_root=maps)
            catalog = CompositeTopologyCatalog(project, map_catalog)

            saved = catalog.save(CompositeTopologyCreate(
                name="a_b", map1_name="a", map1_anchor_node="anchor_a",
                map2_name="b", map2_anchor_node="anchor_b",
            ))

            self.assertEqual(catalog.get("a_b").name, saved.name)
            self.assertFalse(catalog.list()[0]["stale"])
            (maps / "b" / "topology.json").write_text("{}\n", encoding="utf-8")
            self.assertTrue(catalog.list()[0]["stale"])


if __name__ == "__main__":
    unittest.main()
