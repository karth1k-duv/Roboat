"""Read mission input files and persist evidence outside the propulsion lock."""

from dataclasses import dataclass
import math
import time

from gate import GatePose, yaw_error
from roboat.autonomy.navigation import read_zed_yaw_batch
from roboat.core.map_snapshot import read_map_record
from roboat.core.records import write_record
from roboat.missions.runner import Mission
from roboat.simulation.autonomy import SimPerception, yaw_record


MISSION_PERIOD = 0.1
MISSION_MAX_RUN = 600.0


@dataclass
class MissionRun:
    mission: Mission
    token: str
    started: float
    last_tick: float
    heartbeat: float | None = None
    camera: SimPerception | None = None
    last_pose: GatePose | None = None
    last_capture: float | None = None
    yaw_sequence: int = 0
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


def run_local_mission(control, done, imu_directory, map_path):
    while not done.is_set():
        started = time.monotonic()
        flush_evidence(control)
        with control.lock:
            run = control.local_mission if control._mission_active else None
            if run is not None:
                simulated = control.simulated
                pose = control.free_drive.pose if simulated else None
                last = run.mission.state.last
                calibration = control.compass if run.mission.course.raw["magnetometer"] else None
        if run is not None:
            wall = time.time()
            if simulated:
                elapsed = wall - run.last_capture if run.last_capture is not None else 0
                if elapsed > 0:
                    yaw = math.degrees(yaw_error(pose.heading - run.last_pose.heading)) / elapsed
                else:
                    yaw = 0
                run.last_pose, run.last_capture = pose, wall
                run.yaw_sequence += 1
                records = (yaw_record(run.mission.run_id, run.mission.revision, run.yaw_sequence, wall, yaw),)
                chart = run.camera.capture(pose, wall, run.mission.run_id)
                magnetometer = None
            else:
                chart = read_map_record(map_path)
                records, magnetometer = read_zed_yaw_batch(
                    imu_directory, time.time(), preferred=last.source if last else None,
                    after=(last.run_id, last.sequence) if last else None, calibration=calibration)
            control.mission_tick(run, records, chart, magnetometer, now=time.time())
        done.wait(max(0, MISSION_PERIOD - (time.monotonic() - started)))
    flush_evidence(control)
