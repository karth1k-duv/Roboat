"""Read calibrated ZED motion samples without requiring the SDK on other hosts."""

import math
from threading import Event
import time


POLL_SECONDS = 0.01
STALE_SECONDS = 3.0
HEARTBEAT_SECONDS = 0.5
FRAME = "zed_imu_x_forward_y_left_z_up"
UNAVAILABLE_REASONS = {
    "zed_sdk_unavailable": (
        "ZED SDK (pyzed) is not installed; the ZED 2i cameras run as V4L2 previews on this boat."
    ),
    "camera_unavailable": "ZED camera could not be opened.",
    "imu_unavailable": "This ZED reports no IMU.",
    "stale": "ZED IMU stopped delivering samples.",
}


def _unavailable(status, serial_number):
    received = time.time()
    return received, False, {
        "status": status, "reason": UNAVAILABLE_REASONS[status],
        "serial_number": serial_number, "frame": FRAME,
        "angular_velocity_dps": None, "acceleration_mps2": None, "yaw_rate_dps": None,
        "received_seconds": received, "time_source": "host_receive",
    }


def iter_zed_imu(serial_number=None, shutdown=None):
    """Yield (capture_seconds, valid, data) from a camera while it is enabled.

    Vectors are expressed in the camera-mounted IMU coordinate system selected
    in the SDK. Its +Z rotation represents boat yaw only with a level mount
    aligned with the hull. Accelerometer values include gravity.
    """
    done = Event() if shutdown is None else shutdown
    if done.is_set():
        return
    try:
        import pyzed.sl as sl
    except (ImportError, OSError):
        yield _unavailable("zed_sdk_unavailable", serial_number)
        if shutdown is not None:
            while not done.wait(HEARTBEAT_SECONDS):
                yield _unavailable("zed_sdk_unavailable", serial_number)
        return

    while not done.is_set():
        camera = sl.Camera()
        source_serial = serial_number
        status = "camera_unavailable"
        try:
            init = sl.InitParameters()
            init.depth_mode = sl.DEPTH_MODE.NONE
            init.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
            if serial_number is not None:
                init.set_from_serial_number(serial_number)

            result = camera.open(init)
            # Initialization warnings are usable only when the SDK confirms
            # that the camera opened. A measurement always requires success.
            if result == sl.ERROR_CODE.SUCCESS or (result < sl.ERROR_CODE.SUCCESS and camera.is_opened()):
                info = camera.get_camera_information()
                source_serial = int(info.serial_number)
                status = "imu_unavailable"
                if info.sensors_configuration.gyroscope_parameters.is_available:
                    status = "stale"
                    yield from _read_imu(sl, camera, source_serial, done)
        except (OSError, RuntimeError):
            status = "camera_unavailable"
        finally:
            camera.close()

        if not done.is_set():
            yield _unavailable(status, source_serial)
            done.wait(HEARTBEAT_SECONDS)


def _read_imu(sl, camera, serial_number, done):
    data = sl.SensorsData()
    last_stamp_us = 0
    last_sample = time.monotonic()
    while not done.is_set() and time.monotonic() - last_sample < STALE_SECONDS:
        if camera.get_sensors_data(data, sl.TIME_REFERENCE.CURRENT) == sl.ERROR_CODE.SUCCESS:
            imu = data.get_imu_data()
            stamp_us = imu.timestamp.get_microseconds()
            if stamp_us > last_stamp_us:
                acceleration = [float(value) for value in imu.get_linear_acceleration()]
                angular = [float(value) for value in imu.get_angular_velocity()]
                last_stamp_us = stamp_us
                if (len(acceleration) == len(angular) == 3
                        and all(math.isfinite(value) for value in acceleration + angular)):
                    received = time.time()
                    capture_seconds = stamp_us / 1_000_000
                    last_sample = time.monotonic()
                    yield capture_seconds, True, {
                        "status": "sampling", "serial_number": serial_number, "frame": FRAME,
                        "acceleration_mps2": acceleration, "angular_velocity_dps": angular,
                        "yaw_rate_dps": angular[2], "yaw_reference": "imu_positive_z",
                        "acceleration_includes_gravity": True, "received_seconds": received,
                        "time_source": "zed_sdk_epoch",
                    }
        done.wait(POLL_SECONDS)
