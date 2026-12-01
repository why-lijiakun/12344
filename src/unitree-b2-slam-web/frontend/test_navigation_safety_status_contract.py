import unittest
from pathlib import Path


FRONTEND_SRC = Path(__file__).resolve().parent / "src"


class NavigationSafetyStatusContractTest(unittest.TestCase):
    def test_types_expose_navigation_safety_status_and_latest_event(self):
        source = (FRONTEND_SRC / "types" / "index.ts").read_text(encoding="utf-8")

        self.assertIn("export interface NavigationSafetyStatus", source)
        self.assertIn("state: string;", source)
        self.assertIn("phase: string;", source)
        self.assertIn("evidence: SafetyEvidenceStates;", source)
        self.assertIn("navigation_safety?: NavigationSafetyStatus | null;", source)
        self.assertIn("latest_safety_event?: SafetyEvent | null;", source)

    def test_navigation_tab_renders_safety_state_without_restyling_page(self):
        source = (FRONTEND_SRC / "components" / "NavigationTab" / "index.tsx").read_text(encoding="utf-8")

        self.assertIn("const navigationSafety = backendStatus?.navigation_safety ?? null;", source)
        self.assertIn("safetySeverity", source)
        self.assertIn("安全状态", source)
        self.assertIn("Q", source)
        self.assertIn("fault_code", source)

    def test_navigation_tab_exposes_bridge_motion_stop_and_run(self):
        component_source = (
            FRONTEND_SRC / "components" / "NavigationTab" / "index.tsx"
        ).read_text(encoding="utf-8")
        api_source = (FRONTEND_SRC / "services" / "api.ts").read_text(encoding="utf-8")
        types_source = (FRONTEND_SRC / "types" / "index.ts").read_text(encoding="utf-8")

        self.assertIn("bridgeAPI.stop()", component_source)
        self.assertIn("bridgeAPI.run()", component_source)
        self.assertIn("export const bridgeAPI", api_source)
        self.assertIn("bridge_motion_enabled?: boolean | null;", types_source)

    def test_composite_tab_exposes_bridge_motion_stop_and_run(self):
        component_source = (
            FRONTEND_SRC / "components" / "CompositeTopologyTab" / "index.tsx"
        ).read_text(encoding="utf-8")

        self.assertIn("bridgeAPI.stop()", component_source)
        self.assertIn("bridgeAPI.run()", component_source)
        self.assertIn("停止速度", component_source)
        self.assertIn("恢复速度", component_source)

    def test_composite_tab_reuses_live_navigation_visualization_by_map_segment(self):
        component_source = (
            FRONTEND_SRC / "components" / "CompositeTopologyTab" / "index.tsx"
        ).read_text(encoding="utf-8")
        viewer_source = (
            FRONTEND_SRC / "components" / "VisualizationTab" / "PointCloud3DView.tsx"
        ).read_text(encoding="utf-8")

        self.assertIn("useLiveRosView", component_source)
        self.assertIn("liveTransform=", component_source)
        self.assertIn("liveSegmentKey=", component_source)
        self.assertIn("liveHistoryResetKey=", component_source)
        self.assertIn("liveUpdatesPaused=", component_source)
        self.assertIn("preserveLiveDataWhenEmpty", component_source)
        self.assertNotIn("if (!cancelled) { setStatus(null); }", component_source)
        self.assertIn("frozenLiveGroupRef", viewer_source)
        self.assertIn("freezeCurrentLiveLayer", viewer_source)
        self.assertIn("worldCloudMaxPoints", viewer_source)


if __name__ == "__main__":
    unittest.main()
