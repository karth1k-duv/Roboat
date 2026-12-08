"""Read mission input files and persist evidence outside the propulsion lock.

Real time reads the boat's ZED yaw windows and perception map. Simulation reads
the same file formats from the Gazebo bridge, so the mission sees Gazebo exactly
like real sensors.
"""

from dataclasses import dataclass
import time

from roboat.autonomy.navigation import read_zed_yaw_batch
from roboat.core.map_snapshot import read_map_record
from roboat.core.records import write_record
from roboat.missions.runner import Mission


MISSION_PERIOD = 0.1
MISSION_MAX_RUN = 600.0


@dataclass
class MissionRun:
    mission: Mission
    token: str
    started: float
    last_tick: float
    heartbeat: float | None = None
    thrust_sequence: int = 0
    last_thrust_capture: float | None = None
    evidence_ready: bool = False


def flush_evidence(control):
    with control.lock:
        pending = tuple(control.mission_evidence)
        control.mission_evidence.clear()
    if not pending:
        return
    directory = control.mission_evidence_dir
    try:
        directory.mkdir(parents=True, exist_ok=True)
        # A different run can start after an old one stops, before the next flush.
        files = {}
        for record in pending:
            files.setdefault(record.run_id, []).append(record)
        for run_id, records in files.items():
            with (directory / f"{run_id}.jsonl").open("a", encoding="utf-8") as stream:
                for record in records:
                    write_record(stream, record)
            with control.lock:
                run = control.local_mission
                if run is not None and run.mission.run_id == run_id:
                    run.evidence_ready = True
    except (OSError, ValueError):
        with control.lock:
            control._end_mission("Mission evidence could not be saved.", status="aborted")


def mission_inputs(control, imu_directory, map_path):
    """(IMU directory, boat-map path) for the current mode. Simulation never reads boat sensors."""
    if not control.simulated:
        return imu_directory, map_path
    simulator = control.simulator
    return (simulator.imu_dir, simulator.map_path) if simulator.enabled else (None, None)


def feed_calibrator(control, imus):
    """Read the gyro while no mission runs, so the next mission starts with a calibrated bias."""
    with control.lock:
        calibrator = control.gyro_calibrator
        after = calibrator.after
    records, _ = read_zed_yaw_batch(imus, time.time(), after=after)
    with control.lock:
        if control._mission_active or control.gyro_calibrator is not calibrator:
            return
        if control.drive_moving:
            calibrator.moving(time.time())
        for record in records:
            calibrator.add(record)


def run_local_mission(control, done, imu_directory, map_path):
    while not done.is_set():
        started = time.monotonic()
        flush_evidence(control)
        with control.lock:
            run = control.local_mission if control._mission_active else None
            directories = mission_inputs(control, imu_directory, map_path)
            if run is not None:
                last = run.mission.state.last
                calibration = (control.compass if run.mission.course.raw["magnetometer"]
                               and not control.simulated else None)
        if run is not None:
            run.mission.tuning.prefetch()  # Tuning file reads stay outside Pilot's lock.
            imus, chart_path = directories
            chart = read_map_record(chart_path)
            records, magnetometer = read_zed_yaw_batch(
                imus, time.time(), preferred=last.source if last else None,
                after=(last.run_id, last.sequence) if last else None, calibration=calibration)
            control.mission_tick(run, records, chart, magnetometer, now=time.time())
        elif directories[0] is not None:
            feed_calibrator(control, directories[0])
        done.wait(max(0, MISSION_PERIOD - (time.monotonic() - started)))
    flush_evidence(control)
