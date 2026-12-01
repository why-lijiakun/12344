import unittest
from pathlib import Path


BACKEND_DIR = Path(__file__).resolve().parent


class BridgeMotionContractTest(unittest.TestCase):
    def test_bridge_routes_use_shared_motion_enable_service(self):
        adapter_source = (BACKEND_DIR / "ros_adapter.py").read_text(encoding="utf-8")
        main_source = (BACKEND_DIR / "main.py").read_text(encoding="utf-8")

        self.assertIn("from std_srvs.srv import SetBool", adapter_source)
        self.assertIn('"/cmd_vel_bridge/set_motion_enabled"', adapter_source)
        self.assertIn("def set_bridge_motion_enabled", adapter_source)
        self.assertIn('@app.post("/api/bridge/stop"', main_source)
        self.assertIn('@app.post("/api/bridge/run"', main_source)

    def test_status_exposes_bridge_output_state(self):
        adapter_source = (BACKEND_DIR / "ros_adapter.py").read_text(encoding="utf-8")

        self.assertIn('"bridge_motion_enabled"', adapter_source)
        self.assertIn("self.bridge_motion_enabled = None", adapter_source)


if __name__ == "__main__":
    unittest.main()
