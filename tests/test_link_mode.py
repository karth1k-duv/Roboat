import contextlib
import io
import sys
import threading
import time
import unittest
from unittest.mock import MagicMock, patch

from server import (
    ARM, DRIVE, STOP, ArduinoLink, Control, PilotServer, Rejected, SimulatedLink,
    main, run_link, send_stop, serve_hotspot,
)


class LinkModeTest(unittest.TestCase):
    def test_hotspot_https_only_rejects_plaintext_network_bind_and_missing_certificate(self):
        for options in ([], ["--hotspot-tls-pem", "unused", "--bind", "0.0.0.0"]):
            with self.subTest(options=options), patch.object(
                sys, "argv", ["server.py", "--simulate", "--hotspot-bind", "10.42.43.1",
                              "--hotspot-https-only", *options]
            ), contextlib.redirect_stderr(io.StringIO()) as errors:
                with self.assertRaises(SystemExit):
                    main()
                self.assertIn("--hotspot-https-only requires", errors.getvalue())

    def test_oak_address_requires_preview_and_valid_unicast_ipv4(self):
        cases = (
            (["--oak-ip", "192.0.2.10"], {}, "--oak-ip requires --oak-preview"),
            ([], {"ROBOAT_OAK_IPV4": "192.0.2.10"}, "--oak-ip requires --oak-preview"),
            (["--oak-preview", "unused.jpg", "--oak-ip", "255.255.255.255"], {}, "Not a usable camera"),
            (["--oak-preview", "unused.jpg", "--oak-ip", "camera"], {}, "Invalid IPv4 address"),
        )
        for options, environment, message in cases:
            with self.subTest(options=options, environment=environment), patch.dict(
                "os.environ", environment
            ), patch.object(sys, "argv", ["server.py", "--simulate", *options]), \
                    contextlib.redirect_stderr(io.StringIO()) as errors:
                with self.assertRaises(SystemExit):
                    main()
                self.assertIn(message, errors.getvalue())

    def test_https_wraps_the_client_before_dispatch(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        tls = MagicMock()
        client = MagicMock()
        address = ("10.42.43.2", 10000)
        with patch("http.server.ThreadingHTTPServer.__init__", return_value=None):
            server = PilotServer(("10.42.43.1", 8443), control, {}, tls=tls)
        with patch("http.server.ThreadingHTTPServer.process_request_thread") as dispatch:
            server.process_request_thread(client, address)
            tls.wrap_socket.assert_called_once_with(client, server_side=True)
            dispatch.assert_called_once_with(tls.wrap_socket.return_value, address)
            dispatch.reset_mock()
            tls.wrap_socket.side_effect = OSError("TLS handshake rejected")
            server.process_request_thread(client, address)
            client.close.assert_called_once_with()
            dispatch.assert_not_called()

    def test_hotspot_retries_and_reuses_existing_pilot_control(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        done = threading.Event()
        listener = MagicMock()
        listener.__enter__.return_value.handle_request.side_effect = done.set
        cameras = {}
        with patch.object(done, "wait"), patch("server.PilotServer", side_effect=[
            OSError("interface not ready"), listener,
        ]) as server:
            serve_hotspot(("10.42.43.1", 8080), control, cameras, done)
        self.assertEqual(server.call_count, 2)
        server.assert_called_with(("10.42.43.1", 8080), control, cameras)

    def test_switch_disarms_and_drops_leases_before_link_changes(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        link = SimulatedLink()
        control.serial_feedback(None, False, (0, 0))
        control.exchange_actuator(link)
        drive = control.arm(gate=True)["lease"]
        actuator = control.actuator_request("position", {"position": "A"})["lease"]

        transition = control.change_mode("realtime")
        self.assertTrue(transition["simulated"])
        self.assertTrue(transition["mode_transition"])
        self.assertFalse(transition["online"])
        self.assertFalse(transition["armed"])
        self.assertIsNone(transition["gate"])
        with self.assertRaises(Rejected):
            control.arm()
        with self.assertRaises(Rejected):
            control.actuator_request("position", {"lease": actuator, "position": "B"})

        self.assertFalse(control.select_link_mode())
        self.assertFalse(control.status()["mode_transition"])
        control.serial_feedback(None, False, (0, 0))
        with self.assertRaises(Rejected):
            control.drive({"lease": drive, "seq": 1, "forward": 1, "turn": 0, "power": 20})
        with self.assertRaises(Rejected):
            control.arm(gate=True)
        with self.assertRaises(Rejected):
            control.arm()
        control.stop_pending = False  # The link worker acknowledges the STOP before rearming.
        self.assertFalse(control.arm()["simulated"])

    def test_realtime_offline_can_return_to_simulation_without_arduino(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        done = threading.Event()
        worker = threading.Thread(target=run_link, args=(control, done, None, None), daemon=True)
        worker.start()
        try:
            self.wait_for(lambda: control.status()["online"])
            control.change_mode("realtime")
            self.wait_for(lambda: not control.status()["mode_transition"])
            self.assertFalse(control.status()["online"])
            self.assertFalse(control.status()["simulated"])
            control.change_mode("simulation")
            self.wait_for(lambda: control.status()["online"])
            self.assertTrue(control.status()["simulated"])
            self.assertFalse(control.status()["armed"])
        finally:
            done.set()
            control.wake_link.set()
            worker.join(2)
        self.assertFalse(worker.is_alive())

    def test_worker_stops_and_closes_real_link_before_starting_simulation(self):
        control = Control(100, simulated=False, pilot_password="test-Password")
        done = threading.Event()
        calls = []

        class Link:
            supports_actuator = True
            port = None
            close_failed = False

            def send_drive(self, mode, outputs=(0, 0)):
                calls.append(("drive", mode, outputs))
                return lambda: (False, (0, 0))

            def send_actuator(self, command):
                calls.append(("actuator", command))
                return lambda: "A"

            def close(self):
                calls.append(("close",))
                if not self.close_failed:
                    self.close_failed = True
                    if not control.status()["mode_transition"]:
                        raise AssertionError("Mode changed before the old port closed")
                    raise OSError("fake close failure")

        link = Link()
        opened = threading.Event()

        def open_link(*_args, **_kwargs):
            if opened.is_set():
                raise OSError("No monitor available in this test.")
            opened.set()
            return link

        with patch("server.ArduinoLink", side_effect=open_link), patch("server.UNO_MONITOR_RETRY_SECONDS", 0.01):
            worker = threading.Thread(target=run_link, args=(control, done, object(), "TEST"), daemon=True)
            worker.start()
            try:
                self.assertTrue(opened.wait(1))
                control.change_mode("simulation")
                self.wait_for(lambda: control.status()["online"])
                self.assertTrue(control.status()["simulated"])
                self.assertEqual(calls, [("drive", STOP, (0, 0)), ("actuator", "X"), ("close",), ("close",)])
            finally:
                done.set()
                control.wake_link.set()
                worker.join(2)
        self.assertFalse(worker.is_alive())

    def test_stop_revokes_pilot_while_motor_io_is_blocked(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        control.serial_feedback(None, False, (0, 0))
        control.arm()
        done, entered, release, stopped, neutral = (threading.Event() for _ in range(5))
        calls = []

        class Link(SimulatedLink):
            def exchange(self, mode, outputs=(0, 0)):
                calls.append(mode)
                if mode == ARM:
                    entered.set()
                    release.wait(2)
                elif entered.is_set() and mode == STOP:
                    neutral.set()
                return super().exchange(mode, outputs)

        def stop():
            control.stop()
            stopped.set()

        with patch("server.SimulatedLink", Link):
            worker = threading.Thread(target=run_link, args=(control, done, None, None), daemon=True)
            stopper = threading.Thread(target=stop, daemon=True)
            worker.start()
            try:
                self.assertTrue(entered.wait(1))
                stopper.start()
                self.assertTrue(stopped.wait(0.5))
                self.assertFalse(control.status()["armed"])
                release.set()
                self.assertTrue(neutral.wait(1))
                self.assertEqual(calls[:2], [ARM, STOP])
            finally:
                release.set()
                done.set()
                control.poll_link.set()
                worker.join(2)
                if stopper.ident is not None:
                    stopper.join(1)
        self.assertFalse(worker.is_alive())

    def test_stop_discards_in_flight_actuator_acknowledgement(self):
        control = Control(100, simulated=True, pilot_password="test-Password")
        entered, release, stopped = (threading.Event() for _ in range(3))

        class Link(SimulatedLink):
            def exchange_actuator(self, command):
                if command == "A":
                    entered.set()
                    release.wait(2)
                return super().exchange_actuator(command)

        link = Link()
        control.exchange_actuator(link)
        lease = control.actuator_request("arm", {})["lease"]
        control.exchange_actuator(link)
        control.actuator_request("position", {"lease": lease, "position": "A"})

        def stop():
            control.stop()
            stopped.set()

        reader = threading.Thread(target=control.exchange_actuator, args=(link,), daemon=True)
        stopper = threading.Thread(target=stop, daemon=True)
        reader.start()
        try:
            self.assertTrue(entered.wait(1))
            stopper.start()
            self.assertTrue(stopped.wait(0.5))
        finally:
            release.set()
            reader.join(2)
            if stopper.ident is not None:
                stopper.join(1)
        self.assertFalse(reader.is_alive())
        self.assertFalse(control.status()["actuator"]["online"])
        self.assertEqual(control.status()["actuator"]["position"], "B")
        control.exchange_actuator(link)
        self.assertEqual(control.status()["actuator"], {
            "online": True, "position": "B", "armed": False, "pending": False,
        })

    def test_stop_during_b1_reply_wait_precedes_neutral_u92(self):
        self.check_u92_during_b1_reply_wait("stop")

    def test_stop_attempts_servo_reset_when_propulsion_stop_write_fails(self):
        link = MagicMock(supports_actuator=True)
        link.send_drive.side_effect = OSError("propulsion write failed")
        with self.assertRaisesRegex(OSError, "propulsion write failed"):
            send_stop(link)
        link.send_drive.assert_called_once_with(STOP, (0, 0))
        link.send_actuator.assert_called_once_with("X")

    def test_target_change_during_b1_reply_wait_sends_neutral_u92(self):
        self.check_u92_during_b1_reply_wait("drive")

    def test_servo_change_during_b1_reply_wait_preserves_u92(self):
        self.check_u92_during_b1_reply_wait("servo")

    def test_non_neutral_u92_ack_after_neutral_disarms_pilot(self):
        control = Control(100, simulated=False, pilot_password="test-key")
        done = threading.Event()
        serial = MagicMock()
        port = serial.Serial.return_value
        port.write.side_effect = len

        def read(*_args, **_kwargs):
            kind, seq, *payload = port.write.call_args.args[0].decode("ascii").split()
            if kind == "B1":
                mode, = payload[:1]
                return f"OK1 {seq} {int(mode != str(STOP))} 0 0 U1\n".encode("ascii")
            self.assertEqual(payload, ["0", "0"])
            return f"OKU {seq} 17 0\n".encode("ascii")

        port.read_until.side_effect = read
        self.enterContext(patch("server.UNO_RESET_SECONDS", 0))
        control.serial_feedback(None, False, (0, 0))
        control.arm()
        with patch("builtins.print", side_effect=lambda *_args, **_kwargs: done.set()) as log:
            run_link(control, done, serial, "FAKE-UNO")
        self.assertFalse(control.status()["armed"])
        self.assertIn("non-neutral output", log.call_args.args[0])
        self.assertTrue(any(frame.args[0].split()[2:] == [b"0", b"0", b"0"]
                            for frame in port.write.call_args_list))

    def check_u92_during_b1_reply_wait(self, update):
        control = Control(100, simulated=False, pilot_password="test-key")
        done, entered, release, changed = (threading.Event() for _ in range(4))
        serial = MagicMock()
        port = serial.Serial.return_value
        frames = []
        reads = iter(range(100))

        def write(frame):
            frames.append(frame.decode("ascii").split())
            return len(frame)

        def read(*_args, **_kwargs):
            index = next(reads)
            kind, seq, *payload = frames[index]
            if kind == "B1":
                mode, left, right = map(int, payload)
                if mode == DRIVE and (left or right):
                    entered.set()
                    release.wait(2)
                elif update == "stop" and entered.is_set() and mode == STOP:
                    self.assertEqual(frames[index + 1][0::2], ["S1", "X"])
                return f"OK1 {seq} {int(mode != STOP)} {left} {right} S1 U1\n".encode("ascii")
            if kind == "U1":
                if entered.is_set():
                    done.set()
                return f"OKU {seq} {payload[0]} {payload[1]}\n".encode("ascii")
            command, = payload
            position = "A" if command == "A" else "B"
            return f"OKS {seq} {position} {int(command == 'R')}\n".encode("ascii")

        def change():
            if update == "stop":
                control.stop()
            elif update == "servo":
                control.actuator_request("position", {"lease": servo, "position": "A"})
            else:
                control.drive({**drive, "seq": 2, "forward": -1})
            changed.set()

        port.write.side_effect = write
        port.read_until.side_effect = read
        self.enterContext(patch("server.UNO_RESET_SECONDS", 0))
        worker = threading.Thread(target=run_link, args=(control, done, serial, "FAKE-UNO"), daemon=True)
        changer = threading.Thread(target=change, daemon=True)
        worker.start()
        try:
            self.wait_for(lambda: control.status()["online"])
            lease = control.arm()["lease"]
            if update == "servo":
                self.wait_for(lambda: control.status()["actuator"]["online"])
                servo = control.actuator_request("arm", {})["lease"]
            drive = {"lease": lease, "seq": 1, "forward": 1, "turn": 0, "power": 20}
            control.drive(drive)
            u92 = control.u92_target
            self.assertNotEqual(control.u92_target, (0, 0))
            self.assertTrue(entered.wait(1))
            changer.start()
            self.assertTrue(changed.wait(0.5), "Pilot command blocked by the Uno reply wait")
            release.set()
            self.assertTrue(done.wait(1))
        finally:
            done.set()
            release.set()
            worker.join(2)
            if changer.ident is not None:
                changer.join(1)
        self.assertFalse(worker.is_alive())
        drive_index = next(i for i, frame in enumerate(frames)
                           if frame[0] == "B1" and frame[2] == str(DRIVE) and frame[3:] != ["0", "0"])
        follow_up = drive_index + 1
        if update == "stop":
            kind, _, *outputs = frames[follow_up]
            self.assertEqual((kind, outputs), ("B1", [str(STOP), "0", "0"]))
            self.assertEqual(frames[follow_up + 1][0::2], ["S1", "X"])
            follow_up += 2
        kind, _, *outputs = frames[follow_up]
        self.assertEqual(kind, "U1")
        self.assertEqual(tuple(map(int, outputs)), u92 if update == "servo" else (0, 0))

    def test_stop_between_servo_snapshot_and_write_sends_only_stop(self):
        self.check_servo_snapshot(stop=True)

    def test_steering_between_servo_snapshot_and_write_keeps_pending_move(self):
        self.check_servo_snapshot(stop=False)

    def check_servo_snapshot(self, *, stop):
        control = Control(100, simulated=False, pilot_password="test-key")
        simulated_link = SimulatedLink()
        control.exchange_actuator(simulated_link)
        lease = control.actuator_request("arm", {})["lease"]
        control.exchange_actuator(simulated_link)
        control.actuator_request("position", {"lease": lease, "position": "A"})

        serial = MagicMock()
        port = serial.Serial.return_value
        port.write.side_effect = len
        port.read_until.return_value = b"OKS 1 A 0\n"
        link = ArduinoLink(serial, "FAKE-UNO")
        link.supports_actuator = True
        original_lock = control.lock
        change_after_snapshot = True

        class InterleavedLock:
            def __enter__(self):
                original_lock.acquire()

            def __exit__(self, *_args):
                nonlocal change_after_snapshot
                original_lock.release()
                if change_after_snapshot:
                    change_after_snapshot = False
                    if stop:
                        control.stop()
                    else:
                        control._set_targets((10, -10), (15, -15))

        with patch.object(control, "lock", InterleavedLock()):
            control.exchange_actuator(link, prioritize_stop=True)
        if stop:
            port.write.assert_not_called()
        else:
            port.write.assert_called_once_with(b"S1 1 A\n")
            self.assertEqual(control.status()["actuator"]["position"], "A")
        self.assertFalse(control.status()["actuator"]["armed"])

    def wait_for(self, predicate):
        deadline = time.monotonic() + 1
        while not predicate():
            if time.monotonic() >= deadline:
                self.fail("Timed out waiting for the link worker.")
            time.sleep(0.01)
