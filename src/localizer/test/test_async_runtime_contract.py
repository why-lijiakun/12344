#!/usr/bin/env python3

from pathlib import Path
import unittest


SOURCE = Path(__file__).resolve().parents[1] / "src" / "localizer_node.cpp"


def function_body(source: str, signature: str) -> str:
    start = source.index(signature)
    start = source.index("{", start)
    brace = start
    depth = 0
    for index in range(brace, len(source)):
        if source[index] == "{":
            depth += 1
        elif source[index] == "}":
            depth -= 1
            if depth == 0:
                return source[brace:index + 1]
    raise AssertionError(f"unterminated function: {signature}")


class AsyncRuntimeContractTest(unittest.TestCase):
    def test_timer_only_publishes_tf_and_never_runs_icp(self):
        source = SOURCE.read_text(encoding="utf-8")
        timer = function_body(source, "void timerCB()")

        self.assertNotIn("alignWithReport", timer)
        self.assertNotIn("setInput", timer)
        self.assertNotIn("prepareTarget", timer)
        self.assertIn("sendBroadCastTF", timer)

    def test_alignment_worker_owns_submap_and_icp_execution(self):
        source = SOURCE.read_text(encoding="utf-8")
        worker = function_body(source, "void alignmentLoop()")

        self.assertIn("prepareTarget", worker)
        self.assertIn("alignWithReport", worker)
        self.assertIn("m_latest_input", worker)
        self.assertIn("m_request_state.isCurrent", worker)
        self.assertIn("if (!pending_map_path.empty())", worker)
        self.assertIn("preloadMap(pending_map_path)", worker)
        self.assertIn("activateMap(pending_map_path)", worker)
        self.assertIn("tracking_obsoleted_by_relocalization", worker)
        state_snapshot = worker.index("pending_map_path = m_state.pending_map_path")
        request_check = worker.index("request->request_id != state_request_id")
        self.assertLess(state_snapshot, request_check)

    def test_relocalization_submit_does_not_wait_for_icp_mutex(self):
        source = SOURCE.read_text(encoding="utf-8")
        queue = function_body(
            source,
            "localizer::RelocalizationRequestSnapshot queueRelocalization(",
        )

        self.assertNotIn("m_localizer_mutex", queue)
        self.assertIn("m_request_state.submit", queue)
        self.assertIn("m_alignment_cv.notify_one", queue)

    def test_map_switch_relocalization_uses_dedicated_rough_threshold(self):
        source = SOURCE.read_text(encoding="utf-8")
        reloc = function_body(source, "void relocCB(")
        worker = function_body(source, "void alignmentLoop()")

        self.assertIn("request->use_z && request->use_roll_pitch", reloc)
        self.assertIn("isMapSwitchRelocalization(pcd_path)", reloc)
        self.assertIn("pending_map_switch = m_state.pending_map_switch", worker)
        self.assertIn("map_switch_rough_score_thresh", worker)
        self.assertIn("map_switch_refine_score_thresh", worker)
        self.assertIn("rough_score_thresh_override", worker)
        self.assertIn("refine_score_thresh_override", worker)

    def test_relocalization_service_waits_for_lio_readiness(self):
        source = SOURCE.read_text(encoding="utf-8")
        reloc = function_body(source, "void relocCB(")
        wait = function_body(source, "bool waitForLioReady(")

        self.assertIn("waitForLioReady", reloc)
        self.assertIn("relocalizeReadyWaitTimeoutSec", reloc)
        self.assertIn("m_readiness_cv.wait_until", wait)
        self.assertIn("m_lio_readiness.status", wait)
        self.assertIn("LIO_NOT_READY", reloc)
        self.assertNotIn("relocalize" + "_ready_wait_timeout_sec", source)

    def test_tracking_path_does_not_repeat_full_map_publication(self):
        source = SOURCE.read_text(encoding="utf-8")
        worker = function_body(source, "void alignmentLoop()")

        self.assertNotIn("publishMapCloud", worker)


if __name__ == "__main__":
    unittest.main()
