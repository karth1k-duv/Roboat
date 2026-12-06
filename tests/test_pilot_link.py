import unittest
from unittest.mock import patch

from server import ARMED_IDLE_TIMEOUT, BROWSER_TIMEOUT, Control, Rejected


class PilotLinkTest(unittest.TestCase):
    def setUp(self):
        self.now = 1.0
        clock = patch("server.time.monotonic", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.control = Control(100, simulated=True, pilot_password="test-Password")
        self.control.serial_feedback(None, False, (0, 0))

    def arm(self):
        self.lease = self.control.arm()["lease"]
        self.control.serial_feedback(self.lease, True, (0, 0))

    def advance(self, seconds):
        end = self.now + seconds
        while end - self.now > 0.2:
            self.now += 0.2
            self.control.serial_feedback(self.lease, True, (0, 0))
        self.now = end

    def drive(self, seq, forward=1):
        return self.control.drive({
            "lease": self.lease, "seq": seq, "forward": forward, "turn": 0, "power": 50,
        })

    def test_browser_timeout_pauses_both_motor_pairs_without_disarming(self):
        self.arm()
        self.drive(1)
        self.assertGreater(min(self.control.target), 0)
        self.assertGreater(min(self.control.u92_target), 0)

        self.advance(BROWSER_TIMEOUT)
        state = self.control.status()
        self.assertTrue(state["armed"])
        self.assertTrue(state["link_paused"])
        self.assertEqual(self.control.target, (0, 0))
        self.assertEqual(self.control.u92_target, (0, 0))
        self.assertEqual(self.control.serial_target(), (self.lease, (0, 0)))

    def test_only_a_new_drive_packet_resumes_the_paused_lease(self):
        self.arm()
        self.drive(1)
        self.advance(BROWSER_TIMEOUT)

        self.assertEqual(self.control.serial_target(), (self.lease, (0, 0)))
        stale = self.drive(1)
        self.assertTrue(stale["link_paused"])
        self.assertEqual(stale["requested_u92_left_pwm"], 0)

        held = self.drive(2)
        self.assertTrue(held["link_paused"], "a nonzero packet must not end the pause")
        self.assertEqual(self.control.target, (0, 0))
        self.assertEqual(self.control.u92_target, (0, 0))

        neutral = self.drive(3, forward=0)
        self.assertFalse(neutral["link_paused"])
        resumed = self.drive(4)
        self.assertTrue(resumed["armed"])
        self.assertFalse(resumed["link_paused"])
        self.assertGreater(min(self.control.target), 0)
        self.assertGreater(min(self.control.u92_target), 0)
        self.advance(BROWSER_TIMEOUT - 0.01)
        self.assertFalse(self.control.status()["link_paused"])

    def test_armed_idle_timeout_starts_at_arm_even_without_a_drive_packet(self):
        self.arm()
        self.advance(ARMED_IDLE_TIMEOUT - 0.1)
        self.assertTrue(self.control.status()["armed"])
        self.assertTrue(self.control.status()["link_paused"])

        self.advance(0.1)
        with patch.object(self.control, "_disarm", wraps=self.control._disarm) as disarm:
            state = self.control.status()
        disarm.assert_called_once_with("Pilot link lost for 60 s. Disarmed.")
        self.assertFalse(state["armed"])
        self.assertFalse(state["link_paused"])
        with self.assertRaises(Rejected) as error:
            self.drive(1)
        self.assertEqual(error.exception.status, 409)

    def test_neutral_heartbeats_keep_the_lease_past_the_idle_timeout(self):
        self.arm()
        for seq in range(1, int((ARMED_IDLE_TIMEOUT + 5) / 0.1)):
            self.drive(seq, forward=0)
            self.advance(0.1)
            self.control.serial_feedback(self.lease, True, (0, 0))
        state = self.control.status()
        self.assertTrue(state["armed"])
        self.assertFalse(state["link_paused"])

    def test_idle_timeout_counts_from_the_last_packet_and_stop_works_while_paused(self):
        self.arm()
        self.advance(30)
        self.drive(1, forward=0)
        self.advance(ARMED_IDLE_TIMEOUT - 1)
        self.assertTrue(self.control.status()["armed"])
        self.assertFalse(self.control.stop()["armed"])

    def test_autonomy_run_ends_at_the_browser_timeout(self):
        # Ported from the removed gate run: an autonomous drive source stops at the 0.35 s lapse.
        self.control.ros_bridge_ready = True
        self.arm()
        self.drive(1, forward=0)
        token = self.control.ros_start({}, self.lease)["heartbeat_token"]
        self.control.ros_heartbeat(token)
        self.advance(BROWSER_TIMEOUT)

        self.assertEqual(self.control.serial_target(), (self.lease, (0, 0)))
        state = self.control.status()
        self.assertTrue(state["link_paused"])
        self.assertEqual(state["drive_source"], "manual")
        self.assertEqual(self.control.ros_state()["reason"], "Pilot link timed out.")


if __name__ == "__main__":
    unittest.main()
