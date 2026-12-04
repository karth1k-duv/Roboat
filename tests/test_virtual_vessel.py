import math
import unittest

from roboat.simulation.virtual_vessel import DEFAULT_ANCHOR, VirtualVessel, to_geo, to_local


class VirtualVesselTest(unittest.TestCase):
    route = [(0, 7), (6, 11), (6, 19)]
    radius = 1.0

    def vessel_with_plan(self):
        vessel = VirtualVessel()
        vessel.set_plan([vessel.to_geo(*point) for point in self.route], arrival_radius_m=self.radius)
        return vessel

    def run_plan(self):
        vessel = self.vessel_with_plan()
        vessel.start()
        arrivals = []
        previous_index = 0
        for _ in range(2000):
            state = vessel.step(0.1)
            index = state["waypoint_index"]
            if index != previous_index:
                arrivals.append((index, state["pose"]))
                previous_index = index
            if state["status"] == "complete":
                break
        return state, arrivals

    def test_reaches_waypoints_in_order_and_completes(self):
        state, arrivals = self.run_plan()
        self.assertEqual(state["status"], "complete")
        self.assertEqual([index for index, _ in arrivals], [1, 2, 3])
        for (_, pose), (east, north) in zip(arrivals, self.route):
            self.assertLessEqual(math.hypot(pose["east_m"] - east, pose["north_m"] - north), self.radius)
        self.assertEqual(state["pose"], arrivals[-1][1])

    def test_pause_holds_pose_and_resume_advances(self):
        vessel = self.vessel_with_plan()
        vessel.start()
        vessel.step(0.2)
        vessel.pause()
        paused = vessel.state()
        self.assertEqual(paused["status"], "paused")
        self.assertEqual(vessel.step(0.2), paused)
        vessel.start()
        self.assertNotEqual(vessel.step(0.2)["pose"], paused["pose"])

    def test_stop_halts_even_after_more_steps(self):
        vessel = self.vessel_with_plan()
        vessel.start()
        vessel.step(0.2)
        vessel.stop()
        stopped = vessel.state()
        self.assertEqual(stopped["status"], "stopped")
        for _ in range(10):
            self.assertEqual(vessel.step(0.1), stopped)

    def test_rejects_invalid_waypoints_without_changing_plan(self):
        vessel = self.vessel_with_plan()
        before = vessel.state()
        invalid_plans = (
            [{"lat": "39.774", "lon": -86.176}],
            [{"lat": 91, "lon": -86.176}],
            [{"lat": 39.774, "lon": 181}],
            {"lat": 39.774, "lon": -86.176},
            [vessel.to_geo(2001, 0)],
            [],
        )
        for plan in invalid_plans:
            with self.subTest(plan=plan):
                with self.assertRaises(ValueError):
                    vessel.set_plan(plan)
                self.assertEqual(vessel.state(), before)

    def test_reports_virtual_mode_and_growing_position_sigma(self):
        vessel = self.vessel_with_plan()
        initial = vessel.state()
        self.assertEqual(initial["mode"], "virtual")
        self.assertIs(initial["motor_output"], False)
        vessel.start()
        first = vessel.step(0.2)
        later = vessel.step(0.2)
        self.assertGreater(first["position_sigma_m"], initial["position_sigma_m"])
        self.assertGreater(later["position_sigma_m"], first["position_sigma_m"])

    def test_same_plan_and_steps_are_deterministic(self):
        self.assertEqual(self.run_plan(), self.run_plan())

    def test_local_geo_round_trip(self):
        for anchor in (DEFAULT_ANCHOR, (12.0, 179.999)):
            with self.subTest(anchor=anchor):
                lat, lon = to_geo(250.5, -383.25, anchor)
                east, north = to_local(lat, lon, anchor)
                self.assertAlmostEqual(east, 250.5, places=6)
                self.assertAlmostEqual(north, -383.25, places=6)
                self.assertEqual(to_local(*anchor, anchor), (0.0, 0.0))
