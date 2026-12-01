from pathlib import Path


SOURCE = Path(__file__).resolve().parents[1] / "src" / "topo_nav_node.cpp"


def main() -> None:
    text = SOURCE.read_text(encoding="utf-8")
    handler = text[text.index("void handleSetTopologyFile"):text.index("void handlePlanPath")]
    assert "active_goal_reserved_" in handler
    assert "cannot switch topology while a navigation goal is active" in handler
    assert handler.index("active_goal_reserved_") < handler.index("loadTopology(")


if __name__ == "__main__":
    main()
