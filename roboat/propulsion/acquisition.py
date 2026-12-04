"""Passive controller observations and deterministic offline trial streams."""

from http.client import HTTPConnection, HTTPException
import json
import math
import time

from roboat.telemetry.gcs_sources import publish


MOTOR_PERIOD_SECONDS = 0.05
MOTOR_HEARTBEAT_SECONDS = 0.5
SIM_PERIOD_SECONDS = 0.25
OUTPUT_FIELDS = ("requested_left_pwm", "requested_right_pwm", "applied_left_pwm", "applied_right_pwm")


def _pwm(value):
    return value if type(value) is int and -255 <= value <= 255 else None


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _pilot_status(port):
    connection = HTTPConnection("127.0.0.1", port, timeout=0.45)
    try:
        connection.request("GET", "/api/status", headers={"Accept": "application/json"})
        response = connection.getresponse()
        content = response.read(8193)
        if response.status != 200 or len(content) > 8192:
            raise ValueError("Pilot status response was unavailable.")
        status = json.loads(content)
        if not isinstance(status, dict):
            raise ValueError("Pilot status was not a JSON object.")
        return status
    finally:
        connection.close()


def motor_sample(status, received_seconds):
    """Map the Pilot's read-only snapshot to controller feedback and named estimates."""
    if status.get("simulated") is True:
        return _monitor_sample(status, received_seconds)
    applied = (_pwm(status.get("left")), _pwm(status.get("right")))
    requested = (_pwm(status.get("requested_left_pwm")), _pwm(status.get("requested_right_pwm")))
    online = status.get("online") is True and status.get("mode_transition") is False
    is_live = status.get("simulated") is False
    valid = bool(online and is_live and None not in applied)
    ack = status.get("motor_sample_seconds")
    recent_ack = _finite(ack) and received_seconds - 1.0 <= ack <= received_seconds + 0.05
    if ack is not None and not recent_ack:
        valid = False
    data = {
        "mode": "real_time" if is_live else "simulation" if status.get("simulated") is True else "unknown",
        "online": online,
        "armed": status.get("firmware_armed") is True,
        "provenance": "controller_feedback" if valid else "unavailable",
        "pwm_scope": "pilot_two_channel",
        "status_received_seconds": received_seconds,
        "motor_sample_seconds": ack if recent_ack else None,
    }
    data.update(zip(OUTPUT_FIELDS, (*requested, *applied) if valid else (None,) * 4))
    for name in ("estimated_amps_left", "estimated_amps_right", "estimated_amps_total"):
        estimate = status.get(name)
        data[name] = estimate if valid and _finite(estimate) else None
    if not valid:
        if status.get("mode_transition") is True:
            data["reason"] = "Pilot is changing mode."
        elif status.get("online") is not True:
            data["reason"] = "Pilot reports no recent Uno serial acknowledgement."
        elif ack is not None and not recent_ack:
            data["reason"] = "Uno controller feedback is older than 1 s."
        elif None in applied:
            data["reason"] = "Pilot status has no applied PWM."
        else:
            data["reason"] = "Pilot must be online in Real time with recent controller feedback."
    return ack if valid and recent_ack else received_seconds, valid, data


def _monitor_sample(status, received_seconds):
    uno = status.get("uno")
    if not isinstance(uno, dict):
        uno = {}
    reported = uno.get("applied")
    applied = tuple(map(_pwm, reported)) if isinstance(reported, (list, tuple)) and len(reported) == 2 else (None, None)
    ack = uno.get("last_reply_seconds")
    recent_ack = _finite(ack) and received_seconds - 1.0 <= ack <= received_seconds + 0.05
    online = (uno.get("connected") is True and uno.get("mode") == "monitor"
              and status.get("mode_transition") is not True)
    valid = online and recent_ack and None not in applied
    data = {
        "mode": "simulation",
        "online": online,
        "armed": uno.get("firmware_armed") if valid else None,
        "provenance": "controller_feedback" if valid else "unavailable",
        "provenance_detail": "Pilot in Simulation, Uno in monitor mode",
        "uno_mode": uno.get("mode"),
        "pwm_scope": "pilot_two_channel",
        "status_received_seconds": received_seconds,
        "motor_sample_seconds": ack if recent_ack else None,
        "estimated_amps_left": None,
        "estimated_amps_right": None,
        "estimated_amps_total": None,
        "u92_applied": uno.get("u92_applied") if valid else None,
        "warning": uno.get("warning"),
    }
    data.update(zip(OUTPUT_FIELDS, (0, 0, *applied) if valid else (None,) * 4))
    if not valid:
        data["reason"] = uno.get("reason") or (
            "Uno not connected: Pilot did not report monitor status." if not online else
            "Uno monitor reply is stale or incomplete."
        )
    return ack if valid else received_seconds, valid, data


def safety_observation(status, received_seconds=None):
    """Return the source, capture time, validity, and payload for safety feedback."""
    if received_seconds is None:
        received_seconds = time.time()
    if status is not None and status.get("simulated") is False:
        actuator = status.get("actuator")
        return "pilot-state", received_seconds, True, {
            "provenance": "controller_feedback", "online": status.get("online") is True,
            "drive_armed": status.get("armed") is True, "firmware_armed": status.get("firmware_armed") is True,
            "actuator_armed": isinstance(actuator, dict) and actuator.get("armed") is True,
            "applied_left_pwm": status.get("left"), "applied_right_pwm": status.get("right"),
        }
    if status is not None and status.get("simulated") is True:
        capture, valid, motor = _monitor_sample(status, received_seconds)
        safety = {
            key: motor[key] for key in (
                "provenance", "provenance_detail", "uno_mode", "online", "warning",
                "applied_left_pwm", "applied_right_pwm", "u92_applied",
            )
        }
        safety.update(drive_armed=False, firmware_armed=motor["armed"], actuator_armed=None)
        if not valid:
            safety["reason"] = motor["reason"]
        source = "uno-monitor" if motor["uno_mode"] == "monitor" else "pilot-state"
        return source, capture, valid, safety
    reason = "Pilot status is unreachable." if status is None else "Pilot status has no operating mode."
    return "pilot-state", received_seconds, False, {"provenance": "unavailable", "reason": reason}


def poll_motor(recorder, shutdown, port, *, status_reader=_pilot_status,
               clock=time.time, monotonic=time.monotonic):
    previous_key = None
    previous_safety = None
    last_safety_ingest = None
    last_ingest = None
    while not shutdown.is_set():
        started = monotonic()
        try:
            status = status_reader(port)
            received = clock()
            capture, valid, data = motor_sample(status, received)
        except (OSError, HTTPException, ValueError, OverflowError, RecursionError):
            status = None
            received = clock()
            capture, valid, data = received, False, {
                "provenance": "unavailable", "reason": "Pilot status is unavailable."
            }
        # A new ACK time alone is not a change in motor state.
        key = valid, {name: value for name, value in data.items()
                      if name not in ("status_received_seconds", "motor_sample_seconds")}
        safety_source, safety_capture, safety_valid, safety_data = safety_observation(status, received)
        safety = safety_source, safety_valid, safety_data
        now = monotonic()
        if last_ingest is None or key != previous_key or now - last_ingest >= MOTOR_HEARTBEAT_SECONDS:
            source = "uno-monitor" if data.get("uno_mode") == "monitor" else "pilot-status"
            recorder.ingest("motor", source, capture, valid, data)
            previous_key = key
            last_ingest = now
        if (last_safety_ingest is None or safety != previous_safety
                or now - last_safety_ingest >= MOTOR_HEARTBEAT_SECONDS):
            publish(recorder, "safety", safety_source, safety_capture, safety_valid, safety_data)
            previous_safety = safety
            last_safety_ingest = now
        shutdown.wait(max(0, MOTOR_PERIOD_SECONDS - (monotonic() - started)))


def acquire_adapter(recorder, shutdown, kind, source, adapter, *args, **kwargs):
    try:
        for capture, valid, payload in adapter(*args, shutdown=shutdown, **kwargs):
            if shutdown.is_set():
                return
            provenance = "measured" if valid else "unavailable"
            recorder.ingest(kind, source, capture, valid, {**payload, "provenance": provenance})
    except (ImportError, OSError, RuntimeError, ValueError) as error:
        if not shutdown.is_set():
            recorder.ingest(
                kind, source, time.time(), False,
                {"provenance": "unavailable", "reason": f"{type(error).__name__}: {error}"},
            )


def simulation_samples(test_type, configuration, tick):
    """Return reproducible mock data for a test profile at a fixed sample cadence."""
    elapsed = tick * SIM_PERIOD_SECONDS
    scale = {"minn_kota_pair": 1.0, "u92_pair": 0.9, "mixed_four": 1.15}[configuration]
    speed = scale * min(1.5, elapsed * 0.65)
    left, right = (125, 125) if tick else (0, 0)
    yaw = 0.0
    acceleration = 0.65 * scale if elapsed * 0.65 < 1.5 and tick else 0.0
    if test_type == "turn":
        right = 55 if tick else 0
        yaw = min(elapsed * 14.0, 25.0)
        speed *= 0.7
    elif test_type == "stop" and elapsed >= 3.0:
        left = right = 0
        speed = scale * max(0.0, 1.5 - (elapsed - 3.0) * 0.8)
        acceleration = -0.8 * scale if speed > 0 else 0.0
    elif test_type == "individual":
        right = 0
        yaw = min(elapsed * 11.0, 17.0)
        speed *= 0.45
    return {
        "gps": {"ground_speed_mps": speed, "fix": True, "provenance": "simulated",
                "latitude_deg": min(elapsed, 180) * 0.000012, "longitude_deg": 0.0},
        "imu": {"yaw_rate_dps": yaw, "acceleration_mps2": [acceleration, 0.0, 0.0],
                "frame": "body_forward_left_up", "provenance": "simulated"},
        "motor": {**dict(zip(OUTPUT_FIELDS, (left, right, left, right))),
                  "mode": "simulation", "online": True, "provenance": "simulated"},
    }


def experiment_samples(category, test_type, tick):
    """Return reproducible mock observations for a non-propulsion experiment.

    Every payload is labeled simulated so it cannot be mistaken for bench evidence.
    """
    elapsed = tick * SIM_PERIOD_SECONDS
    wave = math.sin(elapsed * 0.8)
    link_down = category == "network" and test_type in ("reconnect", "range") and 4.0 <= elapsed < 6.0
    stopped = category == "safety" and elapsed >= 3.0
    pwm = 0 if stopped or not tick else 60
    return {
        "gps": {"fix": True, "satellites": 12, "ground_speed_mps": abs(0.05 * wave),
                "latitude_deg": wave * 0.00001, "longitude_deg": 0.0,
                "horizontal_accuracy_m": 1.2 + 0.2 * wave, "provenance": "simulated"},
        "imu": {"yaw_rate_dps": 0.4 * wave, "acceleration_mps2": [0.02 * wave, 0.0, 9.81],
                "frame": "body_forward_left_up", "provenance": "simulated"},
        "motor": {**dict(zip(OUTPUT_FIELDS, (pwm, pwm, pwm, pwm))),
                  "mode": "simulation", "online": True, "provenance": "simulated"},
        "measurements": {"asset_id": "propulsion-1", "voltage_v": 13.1 - 0.01 * elapsed,
                         "current_a": 0.5 + 0.1 * pwm, "provenance": "simulated"},
        "camera": {"camera_id": "zed-left", "frame_rate_hz": 30.0 - abs(wave), "dropped_frames": 0,
                   "mean_luma": 120 + 40 * wave, "provenance": "simulated"},
        "network": {"connected": not link_down, "round_trip_ms": None if link_down else 18 + 4 * wave,
                    "signal_dbm": -55 - elapsed if test_type == "range" else -55, "provenance": "simulated"},
        "system": {"cpu_percent": 35 + 10 * wave, "gpu_percent": 20 + 5 * wave,
                   "temperature_c": 48 + 0.1 * elapsed, "disk_free_gb": 40.0, "provenance": "simulated"},
        "safety": {"stop_requested": stopped, "armed": not stopped, "heartbeat_age_s": 0.1,
                   "provenance": "simulated"},
    }


def acquire_samples(recorder, shutdown, source_id, source, adapter, *args, **kwargs):
    """Feed any catalog source from an independent adapter through validated ingest."""
    try:
        for capture, valid, payload in adapter(*args, shutdown=shutdown, **kwargs):
            if shutdown.is_set():
                return
            provenance = payload.get("provenance") or ("measured" if valid else "unavailable")
            try:
                recorder.ingest_sample(source_id, source, capture, valid, {**payload, "provenance": provenance})
            except ValueError as error:
                recorder.ingest(source_id, source, time.time(), False,
                                {"provenance": "unavailable", "reason": f"Rejected sample: {error}"})
    except (ImportError, OSError, RuntimeError, ValueError) as error:
        if not shutdown.is_set():
            recorder.ingest(
                source_id, source, time.time(), False,
                {"provenance": "unavailable", "reason": f"{type(error).__name__}: {error}"},
            )


def run_simulation(recorder, shutdown):
    run_id, tick = None, 0
    capture_start = 0.0
    while not shutdown.is_set():
        with recorder.lock:
            active = recorder.active.summary if recorder.active else None
        if active:
            if run_id != active["run_id"]:
                run_id, tick, capture_start = active["run_id"], 0, time.time()
            capture = capture_start + tick * SIM_PERIOD_SECONDS
            if active.get("category", "propulsion") == "propulsion":
                samples = simulation_samples(active["test_type"], active["configuration"], tick)
            else:
                samples = experiment_samples(active["category"], active["test_type"], tick)
            for kind, data in samples.items():
                if kind in active.get("sources", samples):
                    recorder.ingest(kind, f"simulated-{kind}", capture, True, data, expected_run=run_id)
            tick += 1
        shutdown.wait(SIM_PERIOD_SECONDS)
