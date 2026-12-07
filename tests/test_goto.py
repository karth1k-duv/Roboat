from dataclasses import asdict, replace
from http.client import HTTPConnection
import json
import math
from pathlib import Path
import threading
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from roboat.autonomy.goto import (
    ACQUIRE_DISTANCE_M, ACQUIRE_TIME_S, DEFAULT_GAINS, NO_PROGRESS_S, Fix, Guidance, HeadingEstimate, Point, Yaw,
    distance_bearing,
)
from roboat.core.tuning import TuningStore
from roboat.autonomy.navigation import read_gps, read_yaw
from fake_gazebo import FakeGazebo, point
import server


class GuidanceTests(unittest.TestCase):
    def test_gps_accuracy_marks_hdop_fallback_and_keeps_gst_when_present(self):
        data = {"fix": True, "latitude_deg": 40, "longitude_deg": -86,
                "ground_speed_mps": 0.0, "hdop": 1.2}
        snapshot = {"simulated": False, "gps": {"capture_seconds": 10, "valid": True, "data": data}}
        fix = read_gps(snapshot)
        self.assertAlmostEqual(fix.accuracy_m, 3.6)
        self.assertTrue(fix.accuracy_estimated)
        data.update(horizontal_accuracy_m=0.8, accuracy_source="nmea_gst_horizontal_rms", gst_received_seconds=9.9)
        fix = read_gps(snapshot)
        self.assertEqual(fix.accuracy_m, 0.8)
        self.assertFalse(fix.accuracy_estimated)
        self.assertTrue(fix.accuracy_from_gst)
        self.assertEqual(fix.gst_received_seconds, 9.9)
        data.pop("horizontal_accuracy_m")
        data["hdop"] = True
        fix = read_gps(snapshot)
        self.assertIsNone(fix.accuracy_m)
        self.assertFalse(fix.accuracy_estimated)
        self.assertFalse(fix.accuracy_from_gst)

    def test_distance_bearing_and_pivot_sign(self):
        origin = point()
        fix = Fix(origin, 10, 0.2, 0)
        for east, north, bearing in ((30, 0, 90), (-30, 0, 270), (0, 30, 0), (0, -30, 180)):
            with self.subTest(bearing=bearing):
                distance, measured = distance_bearing(origin, point(east, north))
                self.assertAlmostEqual(distance, 30, places=3)
                self.assertAlmostEqual(measured, bearing, places=4)
        right = Guidance(point(30)).step(10, fix, 0)
        left = Guidance(point(-30)).step(10, fix, 0)
        self.assertGreater(right.left, 0)
        self.assertEqual(right.left, -right.right)
        self.assertLess(left.left, 0)
        self.assertEqual(left.left, -left.right)

    def test_ramp_and_neutral_arrival_hold_are_terminal(self):
        guidance = Guidance(point(north=30), speed_limit=0.3)
        origin = Fix(point(), 10, 0.2, 0)
        self.assertEqual(guidance.step(10, origin, 0).left, 0)
        self.assertAlmostEqual(guidance.step(10.1, origin, 0).left, 0.04)
        close = replace(origin, position=point(north=29), capture=11)
        hold = guidance.step(11, close, None)
        self.assertEqual((hold.status, hold.left, hold.right), ("holding", 0, 0))
        self.assertEqual(guidance.step(11.5, close, None).status, "arrived")
        self.assertEqual(guidance.step(12, origin, 0).status, "arrived")

    def test_acquisition_bounds_and_no_progress(self):
        origin = Fix(point(), 10, 0.2, 0)
        for elapsed, displacement in ((ACQUIRE_TIME_S, 0), (1, ACQUIRE_DISTANCE_M + 0.01)):
            with self.subTest(elapsed=elapsed, displacement=displacement):
                guidance = Guidance(point(north=30), speed_limit=0.1)
                acquiring = guidance.step(10, origin, None)
                self.assertEqual((acquiring.status, acquiring.left, acquiring.right), ("acquiring", 0.1, 0.1))
                fix = replace(origin, position=point(north=displacement), capture=10 + elapsed)
                self.assertIn("Could not acquire", guidance.step(10 + elapsed, fix, 0).reason)
        guidance = Guidance(point(north=30))
        guidance.step(10, origin, 0)
        self.assertIn("No progress", guidance.step(10 + NO_PROGRESS_S, replace(origin, capture=10 + NO_PROGRESS_S), 0).reason)

    def test_heading_from_course_then_yaw_and_opt_in_magnetometer(self):
        estimate = HeadingEstimate()
        fix = Fix(point(), 10, 0.2, 0.6, 358)
        self.assertEqual(estimate.update(10, fix), (None, None))
        self.assertEqual(estimate.update(10, fix, magnetometer_deg=180, forward_confirmed=True), (358, "GPS course"))
        stopped = replace(fix, speed_mps=0)
        heading, source = estimate.update(10.1, stopped, Yaw(40, 10.1, "oak"))
        self.assertAlmostEqual(heading, 2)
        self.assertEqual(source, "oak")
        self.assertEqual(estimate.update(10.4, stopped, Yaw(40, 9, "oak"), 180), (None, None))
        self.assertEqual(HeadingEstimate(use_magnetometer=True).update(10, stopped, magnetometer_deg=85),
                         (85, "magnetometer"))

    def test_recorder_and_imu_adapters_fail_closed(self):
        record = {"valid": True, "capture_seconds": 10, "data": {
            "fix": True, "latitude_deg": 40, "longitude_deg": -86, "horizontal_accuracy_m": 0.5,
            "ground_speed_mps": 1, "course_over_ground_deg": 90,
        }}
        self.assertIsNone(read_gps({"simulated": True, "gps": record}))
        self.assertEqual(read_gps({"simulated": False, "gps": record}).position, Point(40, -86))
        with TemporaryDirectory() as directory:
            path = Path(directory) / "oak-imu.json"
            path.write_text(json.dumps({"schema_version": 1, "capture_seconds": 10, "yaw_rate_dps": 20,
                                        "yaw_reference": "gravity_aligned_up"}), encoding="utf-8")
            self.assertEqual(read_yaw(path.parent, 10.1), Yaw(-20, 10, "oak"))
            self.assertIsNone(read_yaw(path.parent, 10.4))
            self.assertIsNone(read_yaw(path.parent, 9.9))


class ControlTests(unittest.TestCase):
    def setUp(self):
        self.now = 1000.0
        self.enterContext(patch.object(server.time, "monotonic", lambda: self.now))
        self.enterContext(patch.object(server.time, "time", lambda: self.now))
        self.vessel = FakeGazebo(clock=lambda: self.now)
        self.control = server.Control(100, True, pilot_password="fake-password", simulation_only=True,
                                      simulator=self.vessel)
        self.target = asdict(point(north=30))
        self.lease = None
        self.sequence = 0

    def arm(self):
        self.control.stop_pending = False  # Model the worker's completed STOP exchange.
        self.control.serial_feedback(None, False, (0, 0))
        self.lease = self.control.arm()["lease"]
        self.control.serial_feedback(self.lease, True, (0, 0))
        self.drive()
        self.control.serial_target()
        self.tick()

    def drive(self, forward=0, turn=0, **settings):
        self.sequence += 1
        return self.control.drive({"seq": self.sequence, "lease": self.lease, "forward": forward,
                                   "turn": turn, "power": 15, **settings})

    def start(self, **settings):
        return self.control.goto_start({**self.target, **settings}, self.lease)["heartbeat_token"]

    def tick(self, simulated=True, **inputs):
        if simulated and not inputs:
            # Simulation reads Gazebo's GPS and pose; the fake hull stands in for the file bridge.
            fix, heading = self.vessel.navigation()
            inputs = {"fix": fix, "heading": heading}
        self.control.goto_tick(simulated=simulated, **inputs)

    def tick_armed(self, *, browser=True):
        self.control.serial_target()
        self.control.serial_feedback(self.lease, True, (0, 0))
        if browser:
            self.drive()
        self.tick()

    def running(self):
        self.arm()
        token = self.start()
        self.control.goto_heartbeat(token)
        self.tick()
        self.now += 0.1
        self.tick_armed()
        self.assertTrue(self.control.goto_state()["active"])
        self.assertNotEqual(self.control.target, (0, 0))
        return token

    def assert_stopped(self, reason):
        state = self.control.goto_state()
        self.assertFalse(state["active"])
        self.assertIn(reason, state["reason"])
        self.assertEqual(self.control.target, (0, 0))
        self.assertEqual(self.control.u92_target, (0, 0))

    def test_checks_operator_lease_neutral_motor_link_and_mode(self):
        with self.assertRaisesRegex(server.Rejected, "Arm drive"):
            self.start()
        self.arm()
        with self.assertRaisesRegex(server.Rejected, "this browser"):
            self.control.goto_start(self.target, "different-lease")
        self.control.firmware_armed = False
        with self.assertRaisesRegex(server.Rejected, "neutral"):
            self.start()
        self.control.firmware_armed = True
        self.drive(forward=1, power=0)
        with self.assertRaisesRegex(server.Rejected, "neutral"):
            self.start()

    def test_gps_range_and_parameter_gates(self):
        self.arm()
        valid = self.control.nav_fix
        for fix, error in (
            (None, "No valid"), (replace(valid, valid=False), "No valid"),
            (replace(valid, capture=self.now - 1), "stale"),
            (replace(valid, capture=self.now + 1), "timestamp"),
            (replace(valid, accuracy_m=5), "accuracy"),
            (replace(valid, accuracy_m=None), "accuracy"),
        ):
            with self.subTest(fix=fix), self.assertRaisesRegex(server.Rejected, error):
                self.control.nav_fix = fix
                self.start()
        self.control.nav_fix = valid
        for edits, error in ((asdict(point(north=201)), "200 m"), ({"lon": 181}, "latitude"),
                             ({"speed_limit": 1.1}, "100%"), ({"arrival_radius_m": False}, "Arrival radius")):
            with self.subTest(edits=edits), self.assertRaisesRegex(server.Rejected, error):
                self.start(**edits)

    def test_estimated_accuracy_can_start_in_both_modes_and_is_reported(self):
        for simulated in (True, False):
            with self.subTest(simulated=simulated):
                self.control = server.Control(100, simulated, pilot_password="fake-password")
                self.arm()
                self.control.nav_fix = Fix(point(), self.now, 3.6, 0.0, accuracy_estimated=True)
                self.assertEqual(self.control.goto_state()["gps_accuracy_source"], "estimated")
                started = self.control.goto_start({**self.target, "confirm_real_time": True}, self.lease)
                self.assertTrue(started["active"])
                self.assertEqual(started["gps_accuracy_source"], "estimated")
                self.control.nav_fix = Fix(point(), self.now, 0.8, 0.0)
                self.assertEqual(self.control.goto_state()["gps_accuracy_source"],
                                 "simulated" if simulated else "measured")

    def test_recent_gst_blocks_estimated_accuracy_in_real_time(self):
        self.control = server.Control(100, False, pilot_password="fake-password")
        self.arm()
        estimated = Fix(point(), self.now, 3.6, 0.0, accuracy_estimated=True, gst_received_seconds=self.now - 5)
        self.control.nav_fix = estimated
        self.assertEqual(self.control.goto_state()["gps_accuracy_source"], "estimated")
        with self.assertRaisesRegex(server.Rejected, "receiver-reported GST"):
            self.start(confirm_real_time=True)
        self.control.nav_fix = replace(estimated, gst_received_seconds=self.now - 10.01)
        self.start(confirm_real_time=True)
        self.tick(simulated=False, fix=estimated)
        self.assert_stopped("receiver-reported GST")
        self.control.nav_fix = replace(estimated, accuracy_m=0.8, accuracy_estimated=False, accuracy_from_gst=True)
        self.start(confirm_real_time=True)

    def test_go_to_point_acquires_heading_after_forward_dwell(self):
        self.control = server.Control(100, False, pilot_password="fake-password")
        self.arm()
        self.drive(forward=-0.6)
        self.drive()
        fix = Fix(point(), self.now, 1.0, 0.8, 180)
        self.control.nav_fix = fix
        token = self.start(confirm_real_time=True, speed_limit=1.0)
        for sample in range(22):
            self.now = 1000 + sample / 10
            self.control.serial_feedback(self.lease, True, (0, 0))
            self.drive()
            self.control.goto_heartbeat(token)
            course = 180 if sample == 0 else 0
            self.tick(simulated=False, fix=replace(fix, capture=self.now, course_deg=course))
            state = self.control.goto_state()
            if sample < 20:
                self.assertEqual(state["status"], "acquiring")
                self.assertIsNone(state["heading_deg"])
                self.assertEqual(self.control.last_forward, 0.4)
            else:
                self.assertEqual(state["heading_source"], "GPS course")
                self.assertEqual(state["heading_deg"], 0)

    def test_guidance_uses_only_fresh_compass_windows(self):
        for age, source in ((0.5, "magnetometer"), (0.51, None), (-0.1, None)):
            with self.subTest(age=age):
                self.control = server.Control(100, False, pilot_password="fake-password")
                self.arm()
                fix = self.control.nav_fix = Fix(point(), self.now, 1.0, 0.0)
                token = self.start(confirm_real_time=True)
                self.control.goto_heartbeat(token)
                self.control.compass_heading = 15
                self.control.compass_capture = self.now - age
                self.tick(simulated=False, fix=fix)
                self.assertEqual(self.control.goto_state()["heading_source"], source)

    def test_repeated_gps_epoch_cannot_qualify_as_distinct_forward_fixes(self):
        self.control = server.Control(100, False, pilot_password="fake-password")
        self.arm()
        fix = self.control.nav_fix = Fix(point(), self.now, 1.0, 0.8, 180, epoch=123)
        token = self.start(confirm_real_time=True, speed_limit=1.0)
        for sample in range(24):
            self.now = 1000 + sample / 10
            self.control.serial_feedback(self.lease, True, (0, 0))
            self.drive()
            self.control.goto_heartbeat(token)
            self.tick(simulated=False, fix=replace(fix, capture=self.now))
            self.assertEqual(self.control.goto_state()["status"], "acquiring")
            self.assertIsNone(self.control.goto_state()["heading_deg"])

    def test_go_to_point_start_clears_a_remaining_calibration_session(self):
        self.arm()
        self.control.compass_session = {"started": self.now, "samples": []}
        self.start()
        self.assertIsNone(self.control.compass_session)

    def test_invalid_fence_and_outside_target_and_boat(self):
        self.arm()
        directory = self.enterContext(TemporaryDirectory())
        path = self.control.geofence_path = Path(directory) / "autopilot-geofence.json"
        path.write_text("{}", encoding="utf-8")
        with self.assertRaisesRegex(server.Rejected, "invalid"):
            self.start()
        for south, north, error in ((-20, 10, "Target is outside"), (20, 40, "Boat is outside")):
            vertices = [asdict(point(east, y)) for east, y in ((-5, south), (5, south), (5, north), (-5, north))]
            path.write_text(json.dumps({"polygon": vertices}), encoding="utf-8")
            with self.assertRaisesRegex(server.Rejected, error):
                self.start()

    def test_realtime_requires_literal_confirmation(self):
        self.control = server.Control(100, False, pilot_password="fake-password")
        self.arm()
        self.tick(False, fix=Fix(point(), self.now, 0.2, 0.0))
        for confirmation in (None, False, "true", 1):
            with self.subTest(confirmation=confirmation), self.assertRaisesRegex(server.Rejected, "confirmation"):
                self.start(confirm_real_time=confirmation)
        self.start(confirm_real_time=True)
        self.assertEqual(self.control.goto_state()["mode"], "realtime")
        self.tick(False, fix=None)
        self.assert_stopped("No valid GPS")

    def test_browser_heartbeat_cannot_replace_pilot_link_or_resume_after_lapse(self):
        token = self.running()
        for _ in range(4):
            self.now += 0.09
            self.tick_armed(browser=False)
            self.control.goto_heartbeat(token)
        self.assert_stopped("Pilot link timed out")
        self.assertTrue(self.control.status()["link_paused"])
        self.assertTrue(self.control.status()["armed"])
        self.drive(forward=1)
        self.assert_stopped("Pilot link timed out")
        self.drive()
        self.assertFalse(self.control.status()["link_paused"])
        self.control.goto_heartbeat(token)
        self.assert_stopped("Pilot link timed out")

    def test_heartbeat_watchdog_invalid_token_and_first_heartbeat_is_required(self):
        self.arm()
        token = self.start()
        with self.assertRaisesRegex(server.Rejected, "different run"):
            self.control.goto_heartbeat("wrong-token")
        for _ in range(4):
            self.now += 0.1
            self.tick_armed()
            self.assertEqual(self.control.target, (0, 0))
        self.control.goto_heartbeat(token)
        for _ in range(11):
            self.now += 0.1
            self.tick_armed()
        self.assert_stopped("heartbeat timed out")
        self.control.goto_heartbeat(token)
        self.assert_stopped("heartbeat timed out")

    def test_guidance_stall_and_max_run_time(self):
        self.running()
        self.now += 0.15
        self.control.serial_feedback(self.lease, True, (0, 0))
        self.now += 0.16
        self.drive()
        self.assert_stopped("guidance timed out")
        self.start()
        self.control.autopilot.started -= server.GOTO_MAX_RUN
        self.control.autopilot.heartbeat = self.now
        self.assert_stopped("Maximum run time")

    def test_tuned_guidance_gains_apply_live_and_allocation_waits_for_the_next_run(self):
        store = TuningStore(Path(self.enterContext(TemporaryDirectory())) / "custom-tuning.json")
        clock = [0.0]

        def save(**values):
            current = store.load("guidance")
            current["values"].update(values)
            store.save("guidance", current)

        save(**{"/heading_kp": 1.5, "/yaw_rate_per_turn_radps": 1.2, "/no_progress_s": 40})
        self.control.tuning_store = store
        self.running()
        run = self.control.autopilot
        self.assertEqual((run.guidance.gains.heading_kp, run.guidance.gains.no_progress_s), (1.5, 40))
        self.assertEqual(run.guidance.allocation.yaw_rate_per_turn_radps, 1.2)
        self.assertNotEqual(DEFAULT_GAINS.heading_kp, 1.5)
        run.tuning.watchers["guidance"]._monotonic = lambda: clock[0]
        save(**{"/heading_kp": 3.25, "/yaw_rate_per_turn_radps": 2.0})
        clock[0] = math.inf  # Past the watcher's 1 s poll interval.
        self.now += 0.1
        self.tick_armed()
        # The tick never reads the file under Pilot's lock; run_autopilot prefetches outside it.
        self.assertEqual(run.guidance.gains.heading_kp, 1.5)
        run.tuning.prefetch()
        self.now += 0.1
        self.tick_armed()
        self.assertTrue(self.control.goto_state()["active"])
        self.assertEqual(run.guidance.gains.heading_kp, 3.25)  # Live field.
        self.assertEqual(run.guidance.gains.yaw_rate_per_turn_radps, 1.2)  # Latched until the next run.
        self.assertEqual(run.guidance.allocation.yaw_rate_per_turn_radps, 1.2)
        self.now += 0.15
        self.control.serial_feedback(self.lease, True, (0, 0))
        self.now += 0.16
        self.drive()
        self.assert_stopped("guidance timed out")
        self.start()
        following = self.control.autopilot
        self.assertEqual(following.guidance.gains.heading_kp, 3.25)
        self.assertEqual(following.guidance.allocation.yaw_rate_per_turn_radps, 2.0)

    def test_stop_manual_override_disarm_and_mode_cancel(self):
        for action, reason in (
            (lambda: self.drive(turn=0.5), "Manual input"),
            (self.control.stop, "Stopped by the pilot"),
            (self.control.serial_lost, "Motor link disconnected"),
            (lambda: self.control.serial_feedback(self.lease, False, (0, 0)), "controller disarmed"),
            (lambda: self.control.change_mode("realtime"), "Pilot mode changed"),
        ):
            with self.subTest(reason=reason):
                self.running()
                action()
                self.assert_stopped(reason)
                self.assertFalse(self.control.status()["armed"])
                self.control.simulation_only = False

    def test_shared_allocator_applies_selection_balance_and_limits(self):
        self.running()
        self.control.max_power = 40
        self.control.max_total_pwm = 12
        self.control.max_budget_amps = 4
        self.drive(motors="u92", u92_trim=20, budget_amps=3)
        for _ in range(5):
            self.now += 0.1
            self.control.serial_feedback(self.lease, True, (0, 0))
            self.control.serial_target()
            self.drive(motors="u92", u92_trim=20, budget_amps=3)
            self.tick()
        self.assertEqual(self.control.target, (0, 0))
        left, right = self.control.u92_target
        self.assertGreater(left, right)
        self.assertGreater(right, 0)
        self.assertLessEqual(abs(left) + abs(right), int(3 * 255 / 30))

    def test_gazebo_link_reaches_target_thirty_metres_east(self):
        control = self.control
        done = threading.Event()
        sent = []
        target = None
        token = None
        link = server.GazeboLink(self.vessel)
        apply = link.exchange

        def exchange(mode, outputs=(0, 0)):
            sent.append((mode, outputs))
            return apply(mode, outputs)

        def next_frame(delay):
            nonlocal target, token
            self.now += max(delay, 0.05)
            if self.lease is None:
                self.lease = control.arm()["lease"]
            self.drive()
            if token is None:
                self.tick()
            if token is None and control.firmware_armed and control.nav_fix:
                target = point(self.vessel.east + 30, self.vessel.north)
                token = control.goto_start(asdict(target), self.lease)["heartbeat_token"]
            if token is not None and len(sent) % 2 == 0:
                control.goto_heartbeat(token)
                self.tick()
            if control.goto_state()["status"] == "arrived" or len(sent) >= 2400:
                done.set()

        with (patch.object(server, "GazeboLink", return_value=link), patch.object(link, "exchange", exchange),
              patch.object(control.poll_link, "wait", next_frame)):
            server.run_link(control, done, None, None)
        state = control.goto_state()
        self.assertEqual(state["status"], "arrived", state)
        self.assertLessEqual(distance_bearing(control.nav_fix.position, target)[0], 2)
        self.assertTrue(any(mode == server.DRIVE and left > right for mode, (left, right) in sent))
        self.assertEqual(sent[-1], (server.STOP, (0, 0)))
        record, track = control.sim_gps()
        self.assertEqual(record["source"], "gazebo/gps")
        self.assertTrue(any(drive.minn_left > drive.minn_right for drive in self.vessel.published))
        self.assertGreater(distance_bearing(Point(track[0]["lat"], track[0]["lon"]), control.nav_fix.position)[0], 5)


class AutopilotHttpTests(unittest.TestCase):
    def setUp(self):
        self.vessel = FakeGazebo()
        self.control = server.Control(100, True, pilot_password="fake-password", simulation_only=True,
                                      simulator=self.vessel)
        self.server = self.enterContext(server.PilotServer(("127.0.0.1", 0), self.control, {}))
        worker = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True)
        worker.start()
        self.addCleanup(worker.join)
        self.addCleanup(self.server.shutdown)
        self.origin = f"http://127.0.0.1:{self.server.server_port}"

    def request(self, method, action, data=None, *, password="fake-password", origin=True, **extra):
        headers = {"Content-Type": "application/json", "X-Pilot-Password": password, **extra}
        if origin:
            headers["Origin"] = self.origin
        conn = HTTPConnection("127.0.0.1", self.server.server_port, timeout=2)
        try:
            conn.request(method, "/api/gcs/autopilot/" + action, json.dumps(data) if data is not None else None, headers)
            response = conn.getresponse()
            return response.status, json.loads(response.read())
        finally:
            conn.close()

    def test_all_writes_require_password_and_same_origin_and_state_requires_host(self):
        for action in ("goto", "heartbeat"):
            with self.subTest(action=action):
                self.assertEqual(self.request("POST", action, {}, password="")[0], 401)
                self.assertEqual(self.request("POST", action, {}, origin=False)[0], 403)
                self.assertEqual(self.request("POST", action, {}, Host="foreign.test")[0], 403)
                self.assertEqual(self.request("POST", action, {}, **{"Sec-Fetch-Site": "cross-site"})[0], 403)
        self.assertEqual(self.request("GET", "state", password="", Host="foreign.test")[0], 403)
        self.assertEqual(self.request("GET", "state", password="")[0], 200)

    def test_start_heartbeat_and_stop_routes_use_pilot_control(self):
        self.enterContext(patch.multiple(server, BROWSER_TIMEOUT=5, SERIAL_STALE=5))
        self.control.serial_feedback(None, False, (0, 0))
        lease = self.control.arm()["lease"]
        self.control.serial_feedback(lease, True, (0, 0))
        self.control.drive({"seq": 1, "lease": lease, "forward": 0, "turn": 0, "power": 15})
        self.control.serial_target()
        fix, heading = self.vessel.navigation()
        self.control.goto_tick(simulated=True, fix=fix, heading=heading)
        self.assertEqual(self.request("POST", "goto", asdict(point(north=10)))[0], 409)
        code, run = self.request("POST", "goto", asdict(point(north=10)), **{"X-Pilot-Lease": lease})
        self.assertEqual(code, 200, run)
        token = run["heartbeat_token"]
        self.assertEqual(self.request("POST", "heartbeat", {"heartbeat_token": "é"})[0], 409)
        self.assertEqual(self.request("POST", "heartbeat", {"heartbeat_token": token})[0], 200)
        self.assertNotIn("heartbeat_token", self.request("GET", "state")[1])
        code, stopped = self.request("POST", "stop", origin=False, **{"Sec-Fetch-Site": "same-origin"})
        self.assertEqual(code, 200)
        self.assertFalse(stopped["armed"])
        self.assertFalse(stopped["active"])
