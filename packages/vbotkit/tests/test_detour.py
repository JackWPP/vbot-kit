"""绕行决策与离线平面仿真。不连接设备，不把合成轨迹当成实机读数。"""

from __future__ import annotations

import inspect
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from vbotkit.detour import (  # noqa: E402
    FUTURE_WORK,
    BodySectors,
    DetourObservation,
    DetourPlanner,
    FollowDetourSession,
    sectors_from_points,
)
from vbotkit.detour_sim import run_detour_scenarios, scenario_failure  # noqa: E402
from vbotkit.follow import FollowObservation  # noqa: E402


def follow_obs(
    now: float,
    *,
    tag: str = "RANGING",
    distance: float = 2.0,
    angle: float = 15.0,
    posture: int = 1,
    motion: int = 0,
) -> FollowObservation:
    return FollowObservation(
        now=now,
        status={"status": {"posture": posture, "motion": motion}, "age_ms": 20.0},
        uwb={"uwb_state": {"state_name": tag, "battery_percentage": 90}, "age_ms": 20.0},
        ranging={
            "ranging": {
                "distance": distance,
                "distance_filtered": distance,
                "angle": angle,
                "pos_confidence": 80,
            },
            "age_ms": 20.0,
        },
    )


def detour_obs(now: float, *, points=None, x=0.0, y=0.0, yaw=0.0, **kwargs) -> DetourObservation:
    return DetourObservation(follow=follow_obs(now, **kwargs), x=x, y=y, yaw=yaw, points=points)


class SectorTests(unittest.TestCase):
    def test_front_hit_and_clear_sides(self):
        sectors = sectors_from_points([(0.45, 0.0)])
        self.assertLess(sectors.front_m, 0.8)
        self.assertEqual(sectors.left_m, sectors.max_range_m)
        self.assertEqual(sectors.right_m, sectors.max_range_m)

    def test_empty_scan_is_clear_to_max_range(self):
        sectors = sectors_from_points([])
        self.assertEqual(sectors.front_m, sectors.max_range_m)
        self.assertEqual(sectors.left_m, sectors.max_range_m)
        self.assertTrue(sectors.known)

    def test_bad_point_is_an_error(self):
        with self.assertRaises(ValueError):
            sectors_from_points([(float("nan"), 0.0)])


class PlannerTests(unittest.TestCase):
    def setUp(self):
        self.planner = DetourPlanner()

    def _plan(self, points, angle):
        obs = detour_obs(1.0, points=points, angle=angle)
        return self.planner.plan(obs, displacement_m=0.0, window_ready=True)

    def test_blocked_ahead_prefers_the_tag_side(self):
        left = self._plan([(0.4, 0.0)], 25.0)
        right = self._plan([(0.4, 0.0)], -25.0)
        self.assertEqual(left.kind, "bypass")
        self.assertEqual(left.side, "left")
        self.assertGreater(left.body_y, 0.0)
        self.assertEqual(right.side, "right")
        self.assertLess(right.body_y, 0.0)

    def test_blocked_side_is_not_chosen(self):
        # 左侧很近，右侧空，标签在左也只能走右。
        points = [(0.4, 0.0), (0.25, 0.35)]
        plan = self._plan(points, 40.0)
        self.assertEqual(plan.kind, "bypass")
        self.assertEqual(plan.side, "right")

    def test_both_sides_blocked_yields_to_t0(self):
        points = [(0.4, 0.0), (0.25, 0.35), (0.25, -0.35)]
        plan = self._plan(points, 0.0)
        self.assertEqual(plan.kind, "no_bypass")

    def test_missing_perception_does_not_invent_a_gap(self):
        obs = DetourObservation(follow=follow_obs(1.0), x=0.0, y=0.0, yaw=0.0, points=None)
        plan = self.planner.plan(obs, displacement_m=0.0, window_ready=True)
        self.assertEqual(plan.kind, "unknown")

    def test_sector_only_fallback_still_sidesteps(self):
        obs = DetourObservation(
            follow=follow_obs(1.0, angle=10.0),
            x=0.0,
            y=0.0,
            yaw=0.0,
            sectors=BodySectors(front_m=0.4, left_m=3.0, right_m=3.0, known=True),
        )
        plan = self.planner.plan(obs, displacement_m=0.0, window_ready=True)
        self.assertEqual(plan.kind, "bypass")
        self.assertEqual(plan.side, "left")

    def test_moving_or_close_does_not_detour(self):
        obs = detour_obs(1.0, points=[(0.4, 0.0)])
        moving = self.planner.plan(obs, displacement_m=0.4, window_ready=True)
        self.assertEqual(moving.kind, "hold")
        close = DetourObservation(
            follow=follow_obs(1.0, distance=0.5),
            x=0.0,
            y=0.0,
            yaw=0.0,
            points=[(0.4, 0.0)],
        )
        plan = self.planner.plan(close, displacement_m=0.0, window_ready=True)
        self.assertEqual(plan.kind, "hold")
        self.assertEqual(plan.reason, "close_enough")


class SessionTests(unittest.TestCase):
    def _enable(self, session: FollowDetourSession) -> None:
        decision = session.step(detour_obs(0.0, points=[(0.4, 0.0)], distance=2.0))
        self.assertEqual(decision.action, "enable")
        self.assertFalse(decision.writes_velocity)
        self.assertFalse(decision.bypasses_t0)
        self.assertEqual(decision.command["target_state"], 1)
        self.assertEqual(decision.command["mode"], 1)
        self.assertNotIn("linear_x", decision.command)
        session.confirm_enabled()

    def test_stuck_against_front_obstacle_issues_one_local_nav(self):
        session = FollowDetourSession(stuck_after_s=0.5)
        self._enable(session)
        detour = None
        for index in range(1, 12):
            decision = session.step(detour_obs(index * 0.1, points=[(0.4, 0.0)], angle=20.0))
            if decision.action == "detour":
                detour = decision
                break
        self.assertIsNotNone(detour)
        self.assertEqual(detour.command["mode_name"], "NAV_TO_POINT")
        self.assertEqual(detour.command["goal_frame"], "local")
        self.assertFalse(detour.command["pre_check"])
        self.assertGreater(detour.command["y"], 0.0)
        self.assertNotIn("linear_x", detour.command)
        again = session.step(detour_obs(1.3, points=[(0.4, 0.0)], angle=20.0))
        self.assertNotEqual(again.action, "detour")

    def test_tag_loss_during_detour_stops_instead_of_finishing_the_waypoint(self):
        session = FollowDetourSession(stuck_after_s=0.4)
        self._enable(session)
        issued = False
        for index in range(1, 12):
            decision = session.step(detour_obs(index * 0.1, points=[(0.4, 0.0)]))
            if decision.action == "detour":
                issued = True
                break
        self.assertTrue(issued)
        lost = session.step(detour_obs(2.0, points=[(0.4, 0.0)], tag="IDLE"))
        self.assertEqual(lost.action, "disable")
        self.assertEqual(lost.command["target_state"], 0)
        session.confirm_disabled(reason=lost.reason)
        later = session.step(detour_obs(2.5, points=[(0.4, 0.0)], tag="IDLE"))
        self.assertNotEqual(later.action, "detour")

    def test_missing_scan_keeps_official_follow(self):
        session = FollowDetourSession(stuck_after_s=0.4)
        self._enable(session)
        actions = []
        for index in range(1, 15):
            decision = session.step(DetourObservation(follow=follow_obs(index * 0.1), x=0.0, y=0.0, yaw=0.0))
            actions.append(decision.action)
        self.assertNotIn("detour", actions)
        self.assertIn("wait", actions)

    def test_heartbeat_timeout_sends_stop(self):
        session = FollowDetourSession(stuck_after_s=2.0, heartbeat_timeout_s=1.0)
        session.note_heartbeat(0.0)
        self._enable(session)
        session.note_heartbeat(0.2)
        held = session.step(detour_obs(0.5, points=None))
        self.assertNotEqual(held.action, "disable")
        lost = session.step(detour_obs(1.5, points=None))
        self.assertEqual(lost.action, "disable")
        self.assertEqual(lost.command["target_state"], 0)
        self.assertIn("心跳", lost.reason)

    def test_emergency_still_wins(self):
        session = FollowDetourSession()
        decision = session.step(detour_obs(0.0, points=[(0.4, 0.0)], motion=2))
        self.assertEqual(decision.action, "stop")
        self.assertEqual(decision.command["target_state"], 0)


class SimulationTests(unittest.TestCase):
    def test_scenarios_match_the_stuck_detour_contract(self):
        report = run_detour_scenarios()
        self.assertTrue(report["simulation"])
        self.assertTrue(report["not_a_device_reading"])
        self.assertTrue(report["ok"], report["failures"])
        by_label = {item["label"]: item for item in report["episodes"]}
        self.assertGreater(
            by_label["pallet_no_detour"]["final_tag_distance"],
            by_label["pallet_detour"]["final_tag_distance"],
        )
        for item in report["episodes"]:
            self.assertIsNone(scenario_failure(item))
            self.assertFalse(item["entered_obstacle"])
            self.assertEqual(item["velocity_commands"], 0)

    def test_simulator_is_not_a_device_transport(self):
        import vbotkit.detour_sim as sim

        source = inspect.getsource(sim)
        self.assertNotIn("ssh", source)
        self.assertNotIn("connect(", source)
        self.assertNotIn("ProcessTransport", source)
        self.assertNotIn("motion.velocity", source)


class FutureWorkTests(unittest.TestCase):
    def test_minicpm_is_only_a_marker(self):
        markers = {item["id"]: item for item in FUTURE_WORK}
        self.assertEqual(markers["minicpm-robottrack"]["status"], "not_integrated")
        self.assertEqual(markers["lidar_points_capability"]["status"], "not_wired")
        source = inspect.getsource(sys.modules["vbotkit.detour"])
        self.assertNotIn("minicpm", source.lower().replace("minicpm-robottrack", ""))
        self.assertNotIn("import requests", source)


if __name__ == "__main__":
    unittest.main()
