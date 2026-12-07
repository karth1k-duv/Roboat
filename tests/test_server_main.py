from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import os
from pathlib import Path
import signal
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import MagicMock, patch

import server


class ServerMainTest(unittest.TestCase):
    def setUp(self):
        self.directory = Path(self.enterContext(TemporaryDirectory()))
        self.password_file = self.directory / "password"
        self.password_file.write_text("test-key", encoding="ascii")
        self.components = MagicMock()
        self.enterContext(patch.multiple(server, **{
            name: getattr(self.components, name)
            for name in ("Control", "TileCache", "GcsGateway", "MountStore", "PilotServer",
                         "run_link", "run_local_mission")
        }))
        self.previous_sigterm = signal.getsignal(signal.SIGTERM)
        self.addCleanup(signal.signal, signal.SIGTERM, self.previous_sigterm)

    def run_main(self, environment=None, *flags, simulation_only=True):
        argv = ["server.py", "--simulate", "--pilot-password-file", str(self.password_file), *flags]
        if simulation_only:
            argv.append("--simulation-only")
        home = self.directory / "home"
        with (patch.dict(os.environ, environment or {}, clear=True), patch.object(Path, "home", return_value=home),
              patch.object(sys, "argv", argv), redirect_stdout(StringIO())):
            server.main()

    def assert_paths(self, mounts, tiles):
        self.components.MountStore.assert_called_once_with(mounts, server.REPO_DEFAULT)
        self.components.TileCache.assert_called_once_with(tiles, server.DEFAULT_URL)

    def assert_sensor_path(self, path):
        self.assertEqual(self.components.PilotServer.call_args.kwargs["sensor_settings"].path, path)

    @property
    def service_environment(self):
        return {"STATE_DIRECTORY": str(self.directory / "state"), "CACHE_DIRECTORY": str(self.directory / "cache")}

    def test_uses_home_defaults_without_service_directories(self):
        self.run_main()
        self.assert_paths(server.DEFAULT_ACTIVE_PATH, self.directory / "home/roboat-gcs/tiles/sat")
        self.assert_sensor_path(self.directory / "home/roboat-gcs/config/sensor-settings.json")

    def test_camera_rate_options_reach_the_preview_provider(self):
        cv2 = MagicMock()
        for flags, capture, preview, profile in (
            ((), None, 30, "auto"),
            (("--camera-capture-fps", "45", "--camera-preview-fps", "12", "--zed-profile", "vga"), 45, 12, "vga"),
            (("--camera-preview-fps", "60"), None, 30, "auto"),
        ):
            with (self.subTest(flags=flags), patch.dict(sys.modules, {"cv2": cv2}),
                  patch.object(server, "CameraPreview") as camera):
                self.run_main(None, "--camera", "fake-camera", *flags, simulation_only=False)
                camera.assert_called_once()
                self.assertIs(camera.call_args.args[0], cv2)
                self.assertEqual(camera.call_args.kwargs["capture_fps"], capture)
                self.assertEqual(camera.call_args.kwargs["preview_fps"], preview)
                self.assertEqual(camera.call_args.kwargs["zed_profile"], profile)

    def run_cameras(self, environment, *flags):
        with patch.dict(sys.modules, {"cv2": MagicMock()}), patch.object(server, "CameraPreview") as camera:
            self.run_main(environment, "--camera", "front", "--camera", "rear", *flags, simulation_only=False)
        return [call.kwargs for call in camera.call_args_list]

    def test_zed_frame_export_is_off_unless_a_frame_directory_is_set(self):
        for kwargs in self.run_cameras(None):
            self.assertFalse({"frame_export", "camera_id", "export_fps", "export_encoding"} & kwargs.keys())

    def test_zed_frame_directory_names_each_export_by_mount_id(self):
        frames = self.directory / "frames"
        for environment, flags, rate, encoding in (
            (None, ("--zed-frame-dir", str(frames)), 0.0, "raw"),
            ({"ROBOAT_ZED_FRAME_DIR": str(frames)}, ("--zed-export-fps", "4", "--zed-export-encoding", "jpeg"),
             4.0, "jpeg"),
        ):
            with self.subTest(flags=flags):
                front, rear = self.run_cameras(environment, *flags)
                self.assertEqual((front["frame_export"], front["camera_id"], front["export_fps"],
                                  front["export_encoding"]),
                                 (frames / "zed_front.rbf", "zed_front", rate, encoding))
                self.assertEqual((rear["frame_export"], rear["camera_id"]), (frames / "zed_rear.rbf", "zed_rear"))

    def test_zed_export_options_are_validated(self):
        for flag, rate in (("--zed-export-fps", "0.5"), ("--zed-export-fps", "121"), ("--zed-export-fps", "-1"),
                           ("--zed-export-fps", "nan"), ("--zed-export-encoding", "png")):
            with self.subTest(rate=rate), self.assertRaises(SystemExit), redirect_stderr(StringIO()):
                self.run_main(None, flag, rate)

    def test_uses_systemd_state_and_cache_directories(self):
        self.run_main(self.service_environment)
        self.assert_paths(self.directory / "state/sensor-mounts.json", self.directory / "cache/tiles/sat")
        self.assert_sensor_path(self.directory / "state/sensor-settings.json")
        control = self.components.Control.return_value
        self.assertEqual(control.mission_evidence_dir, self.directory / "state/mission-evidence")
        self.assertIs(self.components.run_local_mission.call_args.args[0], control)

    def test_explicit_sensor_settings_path_overrides_systemd_state_directory(self):
        settings = self.directory / "custom-sensor-settings.json"
        self.run_main(self.service_environment, "--sensor-settings", str(settings))
        self.assert_sensor_path(settings)

    def test_explicit_environment_paths_override_systemd_directories(self):
        mounts, tiles = self.directory / "mounts.json", self.directory / "satellite"
        self.run_main({**self.service_environment, "ROBOAT_MOUNTS": str(mounts), "ROBOAT_TILE_CACHE": str(tiles)})
        self.assert_paths(mounts, tiles)

    def test_gazebo_and_ros_bridge_settings_reach_pilot(self):
        with patch.object(server.ros_bridge, "start") as start:
            self.run_main()
            simulator = self.components.Control.call_args.kwargs["simulator"]
            self.assertEqual(simulator.setting, "local")
            self.assertEqual(start.call_args.args[2], "auto")
            self.components.Control.reset_mock()
            self.run_main({"ROBOAT_GAZEBO_HOST": "192.0.2.7", "ROBOAT_ROS_BRIDGE": "off"})
            self.assertEqual(self.components.Control.call_args.kwargs["simulator"].setting, "192.0.2.7")
            self.assertEqual(start.call_args.args[2], "off")
            self.components.Control.reset_mock()
            self.run_main(None, "--gazebo", "off", "--gazebo-output-dir", str(self.directory / "gz"))
            simulator = self.components.Control.call_args.kwargs["simulator"]
            self.assertEqual((simulator.setting, simulator.output_dir), ("off", self.directory / "gz"))
            # Gazebo is on by default, so its camera cards are configured for Simulation.
            self.components.PilotServer.reset_mock()
            self.run_main()
            previews = self.components.PilotServer.call_args.args[2]
            self.assertIn("/api/camera/gazebo-view.jpg", previews)
        with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
            self.run_main(None, "--gazebo", "tcp://bad:80")

    def test_empty_jetson_gazebo_settings_keep_the_defaults(self):
        from roboat.simulation.gazebo_bridge import DEFAULT_OUTPUT

        self.run_main({"ROBOAT_GAZEBO_HOST": "", "ROBOAT_GAZEBO_OUTPUT": ""})
        simulator = self.components.Control.call_args.kwargs["simulator"]
        self.assertEqual((simulator.setting, simulator.output_dir), ("local", DEFAULT_OUTPUT))
        self.run_main({"ROBOAT_GAZEBO_HOST": "192.0.2.7", "ROBOAT_GAZEBO_OUTPUT": "/run/roboat-gazebo"})
        simulator = self.components.Control.call_args.kwargs["simulator"]
        self.assertEqual((simulator.setting, simulator.output_dir), ("192.0.2.7", Path("/run/roboat-gazebo")))

    def test_one_tuning_store_serves_settings_missions_and_go_to_point(self):
        for environment, flags, expected in (
            (None, ("--tuning", str(self.directory / "flag.json")), self.directory / "flag.json"),
            ({"ROBOAT_TUNING": str(self.directory / "env.json")}, (), self.directory / "env.json"),
            (self.service_environment, (), self.directory / "state/tuning.json"),
        ):
            with self.subTest(expected=expected):
                self.run_main(environment, *flags)
                store = self.components.PilotServer.call_args.kwargs["tuning"]
                self.assertIs(self.components.Control.return_value.tuning_store, store)
                self.assertEqual(store.path, expected)

    def test_flags_override_environment_paths(self):
        mounts, tiles = self.directory / "mounts.json", self.directory / "satellite"
        environment = {**self.service_environment, "ROBOAT_MOUNTS": "custom.json", "ROBOAT_TILE_CACHE": "custom"}
        self.run_main(environment, "--mounts", str(mounts), "--tile-cache", str(tiles))
        self.assert_paths(mounts, tiles)

    def test_sigterm_stops_control_before_other_subsystems(self):
        listener = self.components.PilotServer.return_value.__enter__.return_value
        listener.serve_forever.side_effect = lambda **kwargs: signal.raise_signal(signal.SIGTERM)
        self.run_main()

        control = self.components.Control.return_value
        satellite = self.components.TileCache.return_value
        for method in (control.stop, satellite.stop):
            method.assert_called_once_with()
        calls = [call[0] for call in self.components.mock_calls]
        stop = calls.index("Control().stop")
        self.assertLess(stop, calls.index("TileCache().stop"))
        self.assertEqual(signal.getsignal(signal.SIGTERM), self.previous_sigterm)
