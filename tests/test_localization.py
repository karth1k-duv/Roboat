from contextlib import redirect_stderr
from dataclasses import replace
import io
import json
from math import cos, isclose, pi, sin
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, NonCallableMock, patch

from roboat.core.records import Record, read_records
from roboat.localization import fixture, planar_fusion, zed_svo
from roboat.localization.planar_fusion import FusionConfig, GyroDeclaration, fuse
from roboat.localization.pose import tracking_pose, wrap_angle
from roboat.simulation.ros_replay import FUSED_POSE, ZED_POSE, prepare_frames

REPO = Path(__file__).resolve().parents[1]


def fake_sdk(states, stamps_ns, grabs):
    pyzed = ModuleType("pyzed")
    sl = pyzed.sl = ModuleType("pyzed.sl")
    sl.ERROR_CODE = SimpleNamespace(SUCCESS=0, END_OF_SVOFILE_REACHED=11,
                                    CORRUPTED_FRAME=SimpleNamespace(name="CORRUPTED_FRAME"))
    sl.POSITIONAL_TRACKING_STATE = SimpleNamespace(OK=SimpleNamespace(name="OK"),
                                                   SEARCHING=SimpleNamespace(name="SEARCHING"))
    sl.COORDINATE_SYSTEM = SimpleNamespace(RIGHT_HANDED_Z_UP_X_FWD="z_up_x_fwd")
    sl.UNIT = SimpleNamespace(METER="meter")
    sl.DEPTH_MODE = SimpleNamespace(NONE="none", PERFORMANCE="performance")
    sl.POSITIONAL_TRACKING_MODE = SimpleNamespace(GEN_1="gen_1", GEN_3="gen_3")
    sl.REFERENCE_FRAME = SimpleNamespace(WORLD="world")
    for name in ("Camera", "InitParameters", "PositionalTrackingParameters", "RuntimeParameters",
                 "Pose", "Translation", "Orientation"):
        setattr(sl, name, Mock(name=name))
    camera = sl.Camera.return_value
    camera.open.return_value = 0
    camera.enable_positional_tracking.return_value = 0
    camera.get_camera_information.return_value = SimpleNamespace(serial_number=1234)
    camera.grab.side_effect = grabs
    camera.get_position.side_effect = [getattr(sl.POSITIONAL_TRACKING_STATE, state) for state in states]
    pose = sl.Pose.return_value
    # pyzed exposes timestamp as a property in its examples; _read also accepts a method.
    pose.timestamp = NonCallableMock()
    pose.timestamp.get_nanoseconds.side_effect = stamps_ns
    pose.valid = True
    pose.pose_confidence = 80
    yaw = pi / 2
    pose.get_translation.return_value.get.return_value = [1.0, 2.0, 0.1]
    pose.get_orientation.return_value.get.return_value = [0.0, 0.0, sin(yaw / 2), cos(yaw / 2)]
    return pyzed, sl, camera


class ZedSvoTest(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = Path(directory.name)
        self.svo = self.directory / "trial.svo2"
        self.svo.write_bytes(b"fixture")

    def test_ordinary_import_does_not_load_the_sdk(self):
        code = ("import sys, roboat.localization.zed_svo, roboat.localization.planar_fusion, "
                "roboat.simulation.ros_replay; print('pyzed' in sys.modules)")
        output = subprocess.run([sys.executable, "-c", code], cwd=REPO, capture_output=True,
                                text=True, check=True).stdout
        self.assertEqual(output.strip(), "False")

    def test_missing_sdk_is_a_clear_error(self):
        with patch.dict(sys.modules, {"pyzed": None, "pyzed.sl": None}):
            with self.assertRaisesRegex(zed_svo.ZedSvoError, "pyzed is unavailable"):
                list(zed_svo.iter_svo_poses(self.svo))

    def test_offline_setup_valid_and_lost_tracking_then_close(self):
        grabs = [0, SimpleNamespace(name="CORRUPTED_FRAME"), 0, 0, 0, 11]
        _, sl, camera = fake_sdk(["OK", "OK", "SEARCHING", "OK"],
                                 [5_000_000_000, 5_000_000_000, 5_066_000_000, 5_133_000_000], grabs)
        samples = list(zed_svo.iter_svo_poses(self.svo, settings_dir=self.directory, sl=sl))

        init = sl.InitParameters.return_value
        init.set_from_svo_file.assert_called_once_with(str(self.svo))
        self.assertFalse(init.svo_real_time_mode)
        self.assertEqual((init.coordinate_system, init.coordinate_units), ("z_up_x_fwd", "meter"))
        self.assertEqual(init.depth_mode, "none")
        self.assertEqual(Path(init.optional_settings_path), self.directory.resolve())
        tracking = sl.PositionalTrackingParameters.return_value
        self.assertTrue(tracking.enable_imu_fusion)
        self.assertFalse(tracking.enable_area_memory)
        self.assertEqual(tracking.mode, "gen_3")
        camera.get_position.assert_called_with(sl.Pose.return_value, "world")

        # The repeated timestamp is dropped, and the corrupted grab is skipped.
        self.assertEqual([round(capture, 3) for capture, _, _ in samples], [5.0, 5.066, 5.133])
        capture, valid, data = samples[0]
        self.assertTrue(valid)
        self.assertEqual(data["position_m"], [1.0, 2.0, 0.1])
        self.assertAlmostEqual(data["yaw_rad"], pi / 2)
        self.assertEqual(data["confidence"], 0.8)
        self.assertEqual((data["frame"], data["body_frame"], data["clock"]),
                         ("zed_odom", "zed_left_camera_flu", "zed:1234:sdk"))
        self.assertFalse(data["hull_calibrated"])
        self.assertTrue(data["sdk_imu_fusion"])
        self.assertEqual((data["tracking_mode"], data["depth_mode"]), ("GEN_3", "NONE"))
        _, lost_valid, lost = samples[1]
        self.assertFalse(lost_valid)
        self.assertEqual(lost["status"], "SEARCHING")
        self.assertFalse(lost["position_valid"] or lost["heading_valid"])
        self.assertIsNone(lost["position_m"])
        camera.disable_positional_tracking.assert_called_once()
        camera.close.assert_called_once()

        record = Record("run", "zed_pose:1234", 0, capture, "test", "pose_tracking", valid, data)
        position, _, yaw = tracking_pose(record)
        self.assertEqual(position, (1.0, 2.0, 0.1))
        self.assertAlmostEqual(yaw, pi / 2)

    def test_unknown_tracking_mode_is_rejected_before_opening(self):
        _, sl, camera = fake_sdk([], [], [])
        with self.assertRaisesRegex(zed_svo.ZedSvoError, "Unknown tracking mode"):
            list(zed_svo.iter_svo_poses(self.svo, tracking_mode="gen2", sl=sl))
        camera.open.assert_not_called()

    def test_open_failure_closes_without_tracking(self):
        _, sl, camera = fake_sdk([], [], [])
        camera.open.return_value = SimpleNamespace(name="INVALID_SVO_FILE")
        with self.assertRaisesRegex(zed_svo.ZedSvoError, "INVALID_SVO_FILE"):
            list(zed_svo.iter_svo_poses(self.svo, sl=sl))
        camera.disable_positional_tracking.assert_not_called()
        camera.close.assert_called_once()

    def test_cli_writes_records_with_the_imported_sdk(self):
        pyzed, sl, camera = fake_sdk(["OK"], [7_000_000_000], [0, 11])
        output = self.directory / "pose.jsonl"
        with patch.dict(sys.modules, {"pyzed": pyzed, "pyzed.sl": sl}), redirect_stderr(io.StringIO()):
            zed_svo.main([str(self.svo), str(output), "--run-id", "bench", "--revision", "abc",
                          "--no-imu-fusion", "--tracking-mode", "gen1"])
        with output.open(encoding="utf-8") as stream:
            records = list(read_records(stream))
        self.assertEqual([(record.source, record.sequence, record.kind) for record in records],
                         [("zed_pose:1234", 0, "pose_tracking")])
        self.assertFalse(records[0].data["sdk_imu_fusion"])
        self.assertEqual((records[0].data["tracking_mode"], records[0].data["depth_mode"]),
                         ("GEN_1", "PERFORMANCE"))
        self.assertEqual(sl.InitParameters.return_value.depth_mode, "performance")
        self.assertEqual(sl.PositionalTrackingParameters.return_value.mode, "gen_1")
        self.assertFalse(sl.PositionalTrackingParameters.return_value.enable_imu_fusion)
        camera.close.assert_called_once()

    def test_cli_failure_leaves_no_empty_output(self):
        output = self.directory / "pose.jsonl"
        with patch.dict(sys.modules, {"pyzed": None, "pyzed.sl": None}), \
                redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as raised:
            zed_svo.main([str(self.svo), str(output), "--run-id", "bench", "--revision", "abc"])
        self.assertEqual(raised.exception.code, 2)
        self.assertFalse(output.exists())


def visual(sequence, seconds, yaw, *, valid=True, **extra):
    data = {
        "contract": "roboat.pose_tracking.v1", "convention": "ros_rep103_x_forward_y_left_z_up_yaw_ccw",
        "frame": "odom", "body_frame": "camera", "clock": "clock-A", "imu_id": "zed:1",
        "sdk_imu_fusion": True, "status": "OK" if valid else "SEARCHING", "confidence": 0.7 if valid else None,
        "position_m": [seconds, 0.0, 0.0] if valid else None,
        "orientation_xyzw": [0.0, 0.0, sin(yaw / 2), cos(yaw / 2)] if valid else None,
        "yaw_rad": yaw if valid else None, "position_valid": valid, "heading_valid": valid,
    }
    data.update(extra)
    return Record("run", "zed", sequence, seconds, "rev", "pose_tracking", valid, data)


def gyro(sequence, seconds, rate, **extra):
    data = {"yaw_rate_rad_s": rate, "clock": "clock-A", "body_frame": "camera", "imu_id": "imu-B"}
    data.update(extra)
    return Record("run", "imu-B", sequence, seconds, "rev", "imu", True, data)


class PlanarFusionTest(unittest.TestCase):
    def test_visual_only_preserves_visual_values_and_never_holds(self):
        poses = [visual(0, 1.0, 0.5), visual(1, 1.1, 0.0, valid=False), visual(2, 1.2, pi)]
        summary = {}
        outputs = list(fuse(poses, revision="fusion-rev", summary=summary))
        self.assertEqual([record.valid for record in outputs], [True, False, True])
        first, lost, wrapped = (record.data for record in outputs)
        self.assertEqual((first["mode"], first["fused"], first["heading_source"]),
                         ("visual_only", False, "visual"))
        self.assertAlmostEqual(first["yaw_rad"], 0.5)
        self.assertEqual(first["position_m"], [1.0, 0.0])
        self.assertEqual(first["visual_confidence"], 0.7)
        self.assertIsNone(lost["yaw_rad"])
        self.assertEqual(lost["heading_source"], "none")
        self.assertAlmostEqual(abs(wrapped["yaw_rad"]), pi)
        self.assertLess(wrapped["yaw_rad"], pi)
        self.assertFalse(first["hull_calibrated"])
        self.assertEqual(first["gps"], "not_used")
        self.assertEqual(first["provenance"]["pose"],
                         {"run_id": "run", "source": "zed", "sequence": 0, "capture_seconds": 1.0,
                          "revision": "rev"})
        self.assertIsNone(first["provenance"]["gyro"])
        self.assertEqual(outputs[0].revision, "fusion-rev")
        self.assertEqual([record.sequence for record in outputs], [0, 1, 2])
        self.assertEqual(summary["heading_sources"], {"visual": 2, "none": 1})

    def test_heading_crosses_wrap_and_bridges_dropped_frames(self):
        poses = list(fixture.pose_records("run", "rev"))
        gyros = list(fixture.gyro_records("run", "rev"))
        summary = {}
        outputs = list(fuse(poses, gyros, revision="rev", summary=summary))
        self.assertEqual(len(outputs), len(poses))
        self.assertEqual(summary["pose_sequence_gaps"], 1)
        yaws = [record.data["yaw_rad"] for record in outputs if record.data["heading_valid"]]
        self.assertTrue(any(yaw > 3 for yaw in yaws) and any(yaw < -3 for yaw in yaws))
        for record in outputs:
            if record.data["heading_valid"]:
                expected = fixture.truth(record.capture_seconds - fixture.START_SECONDS)[2]
                self.assertTrue(-pi <= record.data["yaw_rad"] < pi)
                self.assertLess(abs(wrap_angle(record.data["yaw_rad"] - expected)), 1e-6)
        sources = [record.data["heading_source"] for record in outputs]
        self.assertEqual(sources[0], "visual")
        self.assertEqual(set(sources[1:]), {"visual_gyro", "gyro_prediction"})
        predicted = [record for record in outputs if record.data["heading_source"] == "gyro_prediction"]
        self.assertEqual(len(predicted), 6)
        for record in predicted:
            self.assertFalse(record.valid)
            self.assertFalse(record.data["position_valid"])
            self.assertIsNone(record.data["position_m"])
            self.assertTrue(record.data["fused"])
            self.assertEqual(record.data["provenance"]["gyro"]["source"], "sim_independent_imu")

    def test_prediction_expires_and_gyro_gap_forces_visual_reset(self):
        poses = [visual(0, 0.0, 0.0), visual(1, 0.1, 0.0, valid=False), visual(2, 0.3, 0.0, valid=False),
                 visual(3, 1.0, 0.1)]
        gyros = [gyro(index, index / 100, 0.0) for index in range(0, 31)]
        config = replace(FusionConfig(), max_prediction_s=0.2)
        sources = [record.data["heading_source"] for record in fuse(poses, gyros, revision="r",
                                                                     config=config)]
        # The gyro stops at 0.30 s, so the 1.0 s frame restarts from vision alone.
        self.assertEqual(sources, ["visual", "gyro_prediction", "none", "visual"])

    def test_invalid_gyro_samples_are_gaps_not_zero_rates(self):
        poses = [visual(0, 0.0, 0.0), visual(1, 0.5, 0.2)]
        gyros = [gyro(0, 0.0, 0.4)] + [gyro(index, index / 100, None) for index in range(1, 51)]
        outputs = list(fuse(poses, gyros, revision="r"))
        self.assertEqual(outputs[1].data["heading_source"], "visual")
        self.assertFalse(outputs[1].data["fused"])

    def test_rejects_clock_frame_and_identity_mismatches(self):
        poses = [visual(0, 0.0, 0.0), visual(1, 0.1, 0.0)]
        cases = [
            ([gyro(0, 0.0, 0.0, clock="clock-B")], GyroDeclaration(), "clock"),
            ([gyro(0, 0.0, 0.0, body_frame="imu")], GyroDeclaration(), "body frame"),
            ([gyro(0, 0.0, 0.0, imu_id="zed:1")], GyroDeclaration(), "already be fused"),
            # A declaration fills missing identity but never overrides a stated mismatch.
            ([gyro(0, 0.0, 0.0, clock="clock-B")], GyroDeclaration(clock="clock-A"), "clock"),
        ]
        for gyros, declaration, message in cases:
            with self.subTest(message=message), self.assertRaisesRegex(ValueError, message):
                list(fuse(poses, gyros, revision="r", declaration=declaration))

        # A ZED IMU record without clock/frame is rejected until declared, and its
        # serial number identifies it as the IMU the SDK already fused.
        zed_imu = Record("run", "zed-imu", 0, 0.0, "rev", "imu", True,
                         {"yaw_rate_dps": 1.0, "serial_number": 1, "frame": "zed_imu_x_forward_y_left_z_up"})
        with self.assertRaisesRegex(ValueError, "clock None"):
            list(fuse(poses, [zed_imu], revision="r"))
        declared = GyroDeclaration("clock-A", "camera")
        with self.assertRaisesRegex(ValueError, "already be fused"):
            list(fuse(poses, [zed_imu], revision="r", declaration=declared))
        # With SDK IMU fusion off, the same IMU is independent of the visual pose.
        visual_only = [visual(0, 0.0, 0.0, sdk_imu_fusion=False), visual(1, 0.1, 0.0, sdk_imu_fusion=False)]
        outputs = list(fuse(visual_only, [zed_imu], revision="r", declaration=declared))
        self.assertEqual(outputs[1].data["provenance"]["gyro_declaration"],
                         {"clock": "clock-A", "body_frame": "camera"})
        anonymous = gyro(0, 0.0, 0.0, imu_id=None)
        with self.assertRaisesRegex(ValueError, "independence is unknown"):
            list(fuse(poses, [anonymous], revision="r"))

    def test_rejects_ambiguous_pose_streams_and_ignores_gps(self):
        with self.assertRaisesRegex(ValueError, "not after"):
            list(fuse([visual(1, 1.0, 0.0), visual(0, 0.5, 0.0)], revision="r"))
        with self.assertRaisesRegex(ValueError, "changes frame"):
            list(fuse([visual(0, 0.0, 0.0), visual(1, 0.1, 0.0, clock="clock-B")], revision="r"))
        other = Record("run", "zed-2", 1, 0.1, "rev", "pose_tracking", True, visual(1, 0.1, 0.0).data)
        with self.assertRaisesRegex(ValueError, "several sources"):
            list(fuse([visual(0, 0.0, 0.0), other], revision="r"))
        bad = visual(0, 0.0, 0.0, yaw_rad=1.0)
        with self.assertRaisesRegex(ValueError, "Pose sequence 0: yaw_rad"):
            list(fuse([bad], revision="r"))
        gps = Record("run", "gps", 0, 0.0, "rev", "gps", True, {"latitude": 0})
        summary = {}
        list(fuse([gps, visual(0, 0.0, 0.0)], revision="r", summary=summary))
        self.assertEqual(summary["ignored"], {"gps": 1})

    def test_config_rejects_unusable_values(self):
        with self.assertRaises(ValueError):
            FusionConfig(max_gyro_gap_s=0)
        with self.assertRaises(ValueError):
            FusionConfig(visual_yaw_std_rad=float("nan"))


class LocalizationReplayTest(unittest.TestCase):
    def test_publishes_valid_zed_and_fused_poses_with_record_frames(self):
        poses = [visual(0, 1.0, pi / 2), visual(1, 1.5, 0.0, valid=False)]
        frames = list(prepare_frames(poses, 1))
        self.assertEqual([(delay, topic) for delay, _, topic, _ in frames], [(0, ZED_POSE), (0.5, None)])
        frame, position, orientation = frames[0][3]
        self.assertEqual((frame, position), ("odom", (1.0, 0.0, 0.0)))
        self.assertAlmostEqual(orientation[2], sin(pi / 4))

        fused = list(fuse(poses, revision="r"))
        frames = list(prepare_frames(fused, 2))
        self.assertEqual([topic for _, _, topic, _ in frames], [FUSED_POSE, None])
        frame, position, orientation = frames[0][3]
        self.assertEqual((frame, position), ("odom", (1.0, 0.0, 0.0)))
        self.assertEqual(orientation[:2], (0.0, 0.0))
        self.assertTrue(isclose(sum(value * value for value in orientation), 1))

    def test_publisher_fills_pose_stamped_from_record_frame(self):
        class Message:
            def __init__(self, **fields):
                self.__dict__.update(fields)

        class PoseStamped:
            def __init__(self):
                self.header = SimpleNamespace(frame_id="", stamp=None)
                self.pose = SimpleNamespace(position=SimpleNamespace(x=0, y=0, z=0),
                                            orientation=SimpleNamespace(x=0, y=0, z=0, w=1))

        modules = {}
        for name, attrs in (("geometry_msgs", {}), ("geometry_msgs.msg", {"PoseStamped": PoseStamped}),
                            ("sensor_msgs", {}), ("sensor_msgs.msg", {"Illuminance": Message}),
                            ("std_msgs", {}), ("std_msgs.msg", {"String": Message})):
            modules[name] = ModuleType(name)
            modules[name].__dict__.update(attrs)
        node = Mock()
        node.create_publisher.side_effect = lambda *args: Mock()
        node.get_clock.return_value.now.return_value.to_msg.return_value = "playback-stamp"
        from roboat.simulation import ros_replay
        with patch.dict(sys.modules, modules):
            publishers, publish = ros_replay.make_publisher(node)
        topics = [call.args[1] for call in node.create_publisher.call_args_list]
        self.assertEqual(topics[:3], ["/roboat/sim/record", "/roboat/sim/pose", "/roboat/sim/illuminance"])
        self.assertEqual(topics[3:], ["/roboat/sim/zed_pose", "/roboat/sim/fused_pose"])
        self.assertFalse(any("cmd" in topic or "tf" in topic for topic in topics))

        record = next(fuse([visual(0, 1.0, pi / 2)], revision="r"))
        (_, _, topic, value), = prepare_frames([record], 1)
        publish(record, topic, value)
        message = publishers[FUSED_POSE].publish.call_args.args[0]
        self.assertEqual((message.header.frame_id, message.header.stamp), ("odom", "playback-stamp"))
        self.assertEqual((message.pose.position.x, message.pose.position.z), (1.0, 0.0))
        self.assertAlmostEqual(message.pose.orientation.z, sin(pi / 4))
        self.assertAlmostEqual(message.pose.orientation.w, cos(pi / 4))
        raw = publishers["record"].publish.call_args.args[0].data
        self.assertEqual(json.loads(raw)["capture_seconds"], 1.0)

    def test_rejects_malformed_localization_payloads(self):
        broken = visual(0, 1.0, 0.0, orientation_xyzw=[0, 0, 0, 2])
        with self.assertRaisesRegex(ValueError, "pose_tracking sequence 0.*unit quaternion"):
            list(prepare_frames([broken], 1))
        fused = next(fuse([visual(0, 1.0, 0.0)], revision="r"))
        fused.data["yaw_rad"] = 4.0
        with self.assertRaisesRegex(ValueError, "planar_pose sequence 0.*wrapped"):
            list(prepare_frames([fused], 1))


class LocalizationCommandTest(unittest.TestCase):
    def test_sample_fusion_and_dry_run_replay(self):
        with TemporaryDirectory() as path:
            directory = Path(path)
            run = lambda *args: subprocess.run([sys.executable, "-m", *args], cwd=REPO,
                                               capture_output=True, text=True, check=True)
            run("roboat.localization.fixture", str(directory), "--revision", "test")
            fused = directory / "fused.jsonl"
            result = run("roboat.localization.planar_fusion", str(directory / "zed_pose.jsonl"),
                         str(fused), "--revision", "test", "--gyro", str(directory / "gyro.jsonl"))
            summary = json.loads(result.stderr)
            self.assertEqual(summary["heading_sources"],
                             {"visual": 1, "visual_gyro": 81, "gyro_prediction": 6})
            for name in ("zed_pose.jsonl", "fused.jsonl"):
                dry = run("roboat.simulation.ros_replay", str(directory / name), "--dry-run",
                          "--speed", "10")
                self.assertIn("Validated 88 records", dry.stdout)
            mismatched = directory / "other_gyro.jsonl"
            mismatched.write_text((directory / "gyro.jsonl").read_text(encoding="utf-8").replace(
                "sim:localization", "sim:other"), encoding="utf-8")
            failed = subprocess.run(
                [sys.executable, "-m", "roboat.localization.planar_fusion", str(directory / "zed_pose.jsonl"),
                 str(directory / "rejected.jsonl"), "--revision", "test", "--gyro", str(mismatched)],
                cwd=REPO, capture_output=True, text=True)
            self.assertEqual(failed.returncode, 2)
            self.assertIn("clock", failed.stderr)
            self.assertFalse((directory / "rejected.jsonl").exists())


if __name__ == "__main__":
    unittest.main()
