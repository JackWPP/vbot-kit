"""跟随监督器的离线测试：只测决策逻辑，不连设备、不伪造设备数据。"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from vbotkit.follow import (  # noqa: E402
    ACTION_DISABLE,
    ACTION_ENABLE,
    ACTION_STOP,
    ACTION_WAIT,
    STATE_ARMING,
    STATE_DEGRADED,
    STATE_FOLLOWING,
    STATE_IDLE,
    STATE_STOPPING,
    FollowObservation,
    FollowSupervisor,
)


def snapshot(
    *,
    now: float = 0.0,
    posture: int = 1,
    motion: int = 0,
    status_age_ms: float = 50.0,
    tag: str = "RANGING",
    distance: float = 1.5,
    confidence: float = 80.0,
    uwb_age_ms: float = 100.0,
    ranging_age_ms: float = 100.0,
    tag_battery: float = 80.0,
) -> FollowObservation:
    return FollowObservation(
        now=now,
        status={
            "status": {"posture": posture, "motion": motion},
            "age_ms": status_age_ms,
        },
        uwb={
            "uwb_state": {"state_name": tag, "battery_percentage": tag_battery},
            "age_ms": uwb_age_ms,
        },
        ranging={
            "ranging": {"distance": distance, "distance_filtered": distance, "pos_confidence": confidence},
            "age_ms": ranging_age_ms,
        },
    )


class FollowSupervisorTests(unittest.TestCase):
    def setUp(self):
        self.supervisor = FollowSupervisor()

    def test_ready_observation_requests_enable_once(self):
        decision = self.supervisor.step(snapshot(now=0.0))
        self.assertEqual(decision.state, STATE_ARMING)
        self.assertEqual(decision.action, ACTION_ENABLE)

        self.supervisor.confirm_enabled()
        decision = self.supervisor.step(snapshot(now=0.5))
        self.assertEqual(decision.state, STATE_FOLLOWING)
        self.assertEqual(decision.action, ACTION_WAIT)

    def test_status_stale_stops_or_degrades(self):
        self.supervisor.step(snapshot(now=0.0))
        self.supervisor.confirm_enabled()
        decision = self.supervisor.step(snapshot(now=1.0, status_age_ms=5000))
        self.assertEqual(decision.state, STATE_DEGRADED)
        self.assertEqual(decision.action, ACTION_WAIT)

        decision = self.supervisor.step(snapshot(now=5.5, status_age_ms=5000))
        self.assertEqual(decision.action, ACTION_DISABLE)
        self.assertEqual(decision.state, STATE_STOPPING)

    def test_tag_offline_degrades_then_stops_after_timeout(self):
        self.supervisor.step(snapshot(now=0.0))
        self.supervisor.confirm_enabled()
        decision = self.supervisor.step(snapshot(now=1.0, tag="IDLE"))
        self.assertEqual(decision.state, STATE_DEGRADED)
        self.assertEqual(decision.action, ACTION_WAIT)
        self.assertIn("tag_offline", decision.reason)

        decision = self.supervisor.step(snapshot(now=5.0, tag="IDLE"))
        self.assertEqual(decision.state, STATE_STOPPING)
        self.assertEqual(decision.action, ACTION_DISABLE)

    def test_emergency_motion_requests_stop(self):
        decision = self.supervisor.step(snapshot(now=0.0, motion=2))
        self.assertEqual(decision.state, STATE_STOPPING)
        self.assertEqual(decision.action, ACTION_STOP)

    def test_non_standing_posture_waits_without_enabling(self):
        decision = self.supervisor.step(snapshot(now=0.0, posture=2))
        self.assertEqual(decision.state, STATE_IDLE)
        self.assertEqual(decision.action, ACTION_WAIT)
        self.assertIn("posture_not_standing", decision.reason)

    def test_hard_stop_distance_disables(self):
        decision = self.supervisor.step(snapshot(now=0.0, distance=6.0))
        self.assertEqual(decision.action, ACTION_DISABLE)
        self.assertEqual(decision.state, STATE_STOPPING)

    def test_low_confidence_degrades_before_enable(self):
        decision = self.supervisor.step(snapshot(now=0.0, confidence=5.0))
        self.assertEqual(decision.state, STATE_DEGRADED)
        self.assertEqual(decision.action, ACTION_WAIT)
        self.assertIn("confidence_low", decision.reason)

    def test_missing_uwb_state_waits(self):
        decision = self.supervisor.step(
            FollowObservation(now=0.0, status={"status": {"posture": 1, "motion": 0}, "age_ms": 10})
        )
        self.assertEqual(decision.state, STATE_IDLE)
        self.assertIn("/uwb/state", decision.reason)

    def test_stale_ranging_degrades(self):
        self.supervisor.step(snapshot(now=0.0))
        self.supervisor.confirm_enabled()
        decision = self.supervisor.step(snapshot(now=1.0, ranging_age_ms=9000))
        self.assertEqual(decision.state, STATE_DEGRADED)
        self.assertIn("ranging_stale", decision.reason)

    def test_device_uwb_envelope_exposes_filtered_distance_and_angle(self):
        observation = FollowObservation(
            now=0.0,
            status={"status": {"posture": 1, "motion": 0}, "age_ms": 10},
            uwb={"uwb_state": {"state_name": "RANGING", "battery_percentage": 80}, "age_ms": 10},
            ranging={
                "uwb_ranging": {
                    "distance_m": 1.4,
                    "distance_filtered_m": 1.25,
                    "angle_deg": 4.0,
                    "angle_filtered_deg": -12.0,
                    "pos_confidence": 70,
                },
                "age_ms": 20,
            },
        )
        self.assertEqual(observation.distance(), 1.25)
        self.assertEqual(observation.angle_deg(), -12.0)
        decision = self.supervisor.step(observation)
        self.assertEqual(decision.action, ACTION_ENABLE)

    def test_history_and_reset(self):
        self.supervisor.step(snapshot(now=0.0))
        self.supervisor.reset()
        self.assertEqual(self.supervisor.state, STATE_IDLE)
        self.assertTrue(self.supervisor.history)


if __name__ == "__main__":
    unittest.main()
