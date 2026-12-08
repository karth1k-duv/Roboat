"""GPS-free local state in meters and radians (start pose, X forward, Y left, yaw CCW)."""

from dataclasses import dataclass, fields
import json
from math import atan2, cos, exp, expm1, hypot, inf, isfinite, isnan, sin, sqrt
from pathlib import Path

from roboat.core.records import Record
from roboat.localization import matrix
from roboat.localization.pose import CONVENTION, finite, wrap_angle

_CONFIG_DIR = Path(__file__).resolve().parents[2] / "config"
State = tuple[float, float, float, float, float]
CALIBRATIONS = ("placeholder_simulation_only", "practice_measured")
Point = tuple[float, float]


def _positive(value: float, name: str) -> float:
    value = finite(value, name)
    if value <= 0:
        raise ValueError(f"{name} must be positive.")
    return value


def _time(value: float) -> float:
    value = finite(value, "capture_seconds")
    if value < 0:
        raise ValueError("capture_seconds must be nonnegative.")
    return value


def _config_object(path: str | Path) -> dict:
    with Path(path).open(encoding="utf-8") as stream:
        data = json.load(stream)
    if not isinstance(data, dict) or type(data.get("version")) is not int or data["version"] != 1:
        raise ValueError(f"{path} must be a version 1 config object.")
    if "note" in data and not isinstance(data["note"], str):
        raise ValueError(f"{path} note must be a string.")
    return {key: value for key, value in data.items() if key not in {"version", "note"}}


@dataclass(frozen=True)
class EkfConfig:
    initial_position_sigma_m: float
    initial_heading_sigma_rad: float
    initial_surge_sigma_mps: float
    initial_bias_sigma_radps: float
    position_walk_m_per_sqrt_s: float
    gyro_noise_rad_per_sqrt_s: float
    surge_walk_mps_per_sqrt_s: float
    bias_walk_radps_per_sqrt_s: float
    buoy_range_sigma_m: float
    buoy_bearing_sigma_rad: float
    heading_sigma_rad: float
    speed_sigma_mps: float
    buoy_gate_chi2: float
    heading_gate_chi2: float
    speed_gate_chi2: float
    min_buoy_range_m: float
    max_predict_step_s: float
    max_prediction_age_s: float
    max_position_correction_age_s: float
    max_position_sigma_m: float
    max_heading_sigma_rad: float
    # Stereo depth error grows with the square of range: 1-sigma added per square meter. Zero keeps
    # the fixed buoy_range_sigma_m.
    buoy_range_sigma_per_m2: float = 0.0
    # Beyond this range a buoy corrects only the bearing, and it neither starts nor moves a course map
    # track: far stereo ranges are off by meters for seconds at a time, so their errors do not
    # average out, while far bearings stay within a fraction of a degree.
    max_buoy_range_m: float = inf
    # Starting gyro bias from the quiet gyro before a mission (gyro_calibration.py): the newest
    # window used, the shortest window accepted, and how far the floating hull may turn unseen
    # during it, which the gyro cannot tell from bias.
    gyro_calibration_window_s: float = 60.0
    gyro_calibration_min_s: float = 5.0
    gyro_calibration_yaw_allowance_rad: float = 0.0175

    def __post_init__(self) -> None:
        for field in fields(self):
            if field.name == "buoy_range_sigma_per_m2":
                if finite(self.buoy_range_sigma_per_m2, field.name) < 0:
                    raise ValueError(f"{field.name} must be nonnegative.")
                continue
            if field.name == "max_buoy_range_m":
                if isnan(self.max_buoy_range_m) or self.max_buoy_range_m <= self.min_buoy_range_m:
                    raise ValueError(f"{field.name} must exceed min_buoy_range_m.")
                continue
            value = _positive(getattr(self, field.name), field.name)
            if "_sigma_" in field.name or field.name.endswith("_per_sqrt_s"):
                variance = value * value
                if not isfinite(variance) or variance == 0:
                    raise ValueError(f"{field.name} must have a representable positive variance.")
        if not 2 <= self.gyro_calibration_min_s <= self.gyro_calibration_window_s:
            raise ValueError("gyro_calibration_min_s must be at least 2 s and at most the window.")

    def buoy_range_sigma(self, range_m: float) -> float:
        """Range 1-sigma for a buoy seen at range_m."""
        return hypot(self.buoy_range_sigma_m, self.buoy_range_sigma_per_m2 * range_m * range_m)

    @classmethod
    def load(cls, path: str | Path = _CONFIG_DIR / "ekf.json") -> "EkfConfig":
        data = _config_object(path)
        names = {field.name for field in fields(cls)}
        if data.keys() != names:
            raise ValueError(f"EKF settings differ from schema: {', '.join(sorted(data.keys() ^ names))}.")
        return cls(**data)


@dataclass(frozen=True)
class ThrustSpeedConfig:
    speed_time_constant_s: float
    points: tuple[Point, ...]
    calibration: str = "placeholder_simulation_only"

    def __post_init__(self) -> None:
        _positive(self.speed_time_constant_s, "speed_time_constant_s")
        if self.calibration not in CALIBRATIONS:
            raise ValueError(f"Thrust calibration must be one of {', '.join(CALIBRATIONS)}.")
        if not isinstance(self.points, tuple) or any(
            not isinstance(point, tuple) or len(point) != 2 for point in self.points
        ):
            raise ValueError("Thrust-speed points must be pairs.")
        points = tuple((finite(thrust, "thrust_fraction"), finite(speed, "surge_mps"))
                       for thrust, speed in self.points)
        if not points or points[0][0] != -1 or points[-1][0] != 1 or (0, 0) not in points:
            raise ValueError("Thrust table must cover [-1, 1] and include zero thrust at zero speed.")
        if any(a[0] >= b[0] or a[1] > b[1] for a, b in zip(points, points[1:])):
            raise ValueError("Thrust must increase strictly and surge speed must be nondecreasing.")

    @classmethod
    def load(cls, path: str | Path = _CONFIG_DIR / "thrust-speed.json") -> "ThrustSpeedConfig":
        data = _config_object(path)
        if (not {"speed_time_constant_s", "points"} <= data.keys()
                or data.keys() - {"speed_time_constant_s", "points", "calibration"}
                or not isinstance(data["points"], list)):
            raise ValueError("Thrust config requires speed_time_constant_s and a points array.")
        points = []
        for row in data["points"]:
            if not isinstance(row, dict) or row.keys() != {"thrust_fraction", "surge_mps"}:
                raise ValueError("Each thrust point requires thrust_fraction and surge_mps.")
            points.append((row["thrust_fraction"], row["surge_mps"]))
        return cls(data["speed_time_constant_s"], tuple(points),
                   data.get("calibration", "placeholder_simulation_only"))

    def target_surge_mps(self, thrust_fraction: float) -> float:
        thrust = finite(thrust_fraction, "thrust_fraction")
        if not -1 <= thrust <= 1:
            raise ValueError("thrust_fraction must be in [-1, 1].")
        for (low, slow), (high, fast) in zip(self.points, self.points[1:]):
            if thrust <= high:
                weight = (thrust - low) / (high - low)
                return (1 - weight) * slow + weight * fast
        raise AssertionError("Validated thrust table must cover the command range.")

    def thrust_for_surge(self, surge_mps: float) -> float:
        """Invert the steady-state table, compensating a deadband with its edge thrust."""
        surge = finite(surge_mps, "surge_mps")
        if surge == 0:
            return 0.0
        points = self.points if surge > 0 else tuple((-t, -v) for t, v in reversed(self.points))
        magnitude = abs(surge)
        for (low, slow), (high, fast) in zip(points, points[1:]):
            if low >= 0 and slow < magnitude <= fast:
                weight = (magnitude - slow) / (fast - slow)
                return (1 if surge > 0 else -1) * ((1 - weight) * low + weight * high)
        return 1.0 if surge > 0 else -1.0


def predict_model(
    state: State, gyro_yaw_rate_radps: float, target_surge_mps: float, dt_s: float, tau_s: float,
) -> tuple[State, matrix.Matrix]:
    """Return the discrete motion and its analytic state Jacobian."""
    x, y, heading, speed, bias = state
    heading_change = (gyro_yaw_rate_radps - bias) * dt_s
    if not isfinite(heading_change):
        raise ArithmeticError("Predicted heading change must be finite.")
    mid_heading = heading + 0.5 * heading_change
    forward_x, forward_y = cos(mid_heading), sin(mid_heading)
    decay = exp(-dt_s / tau_s)
    speed_weight = -expm1(-dt_s / tau_s)
    speed_integral_s = tau_s * speed_weight
    distance = speed * speed_integral_s + target_surge_mps * (dt_s - speed_integral_s)
    predicted = (x + distance * forward_x, y + distance * forward_y, wrap_angle(heading + heading_change),
                 decay * speed + speed_weight * target_surge_mps, bias)
    dx_dheading, dy_dheading = -distance * forward_y, distance * forward_x
    jacobian = [
        [1., 0., dx_dheading, speed_integral_s * forward_x, -0.5 * dt_s * dx_dheading],
        [0., 1., dy_dheading, speed_integral_s * forward_y, -0.5 * dt_s * dy_dheading],
        [0., 0., 1., 0., -dt_s],
        [0., 0., 0., decay, 0.],
        [0., 0., 0., 0., 1.],
    ]
    return predicted, jacobian


def buoy_model(state: State, landmark_m: Point, min_range_m: float) -> tuple[Point, matrix.Matrix] | None:
    """Return predicted range and CCW bearing with their analytic state Jacobian."""
    dx, dy = landmark_m[0] - state[0], landmark_m[1] - state[1]
    distance = hypot(dx, dy)
    if distance < min_range_m:
        return None
    unit_x, unit_y = dx / distance, dy / distance
    return (distance, wrap_angle(atan2(dy, dx) - state[2])), [
        [-unit_x, -unit_y, 0., 0., 0.],
        [unit_y / distance, -unit_x / distance, -1., 0., 0.],
    ]


@dataclass(frozen=True)
class LocalEstimate:
    capture_seconds: float
    state: State
    covariance: tuple[tuple[float, ...], ...]
    valid: bool
    position_sigma_m: float
    heading_sigma_rad: float
    prediction_age_s: float
    correction_age_s: float | None
    position_correction_age_s: float | None

    def to_record(self, *, run_id: str, source: str, sequence: int, revision: str) -> Record:
        x, y, heading, speed, bias = self.state
        return Record(run_id, source, sequence, self.capture_seconds, revision, "local_state", self.valid, {
            "contract": "roboat.local_state.v1",
            "convention": CONVENTION,
            "frame": "start_pose",
            "x_m": x, "y_m": y, "heading_rad": heading,
            "surge_speed_mps": speed, "gyro_yaw_bias_radps": bias,
            "covariance": self.covariance,
            "position_sigma_m": self.position_sigma_m, "heading_sigma_rad": self.heading_sigma_rad,
            "prediction_age_s": self.prediction_age_s, "correction_age_s": self.correction_age_s,
            "position_correction_age_s": self.position_correction_age_s,
        })


class LocalEKF:
    """Single-writer estimator. Inputs and estimate queries share one capture clock."""

    def __init__(self, config: EkfConfig | None = None, thrust: ThrustSpeedConfig | None = None):
        self.config = EkfConfig.load() if config is None else config
        self.thrust = ThrustSpeedConfig.load() if thrust is None else thrust
        config = self.config
        self._process_variance = [value * value for value in (
            config.position_walk_m_per_sqrt_s, config.position_walk_m_per_sqrt_s,
            config.gyro_noise_rad_per_sqrt_s, config.surge_walk_mps_per_sqrt_s, config.bias_walk_radps_per_sqrt_s,
        )]
        self.reset()

    def reset(self) -> None:
        self._capture_seconds: float | None = None
        self._start_seconds: float | None = None
        self._correction_seconds: float | None = None
        self._position_correction_seconds: float | None = None
        self._state: State = (0., 0., 0., 0., 0.)
        self._covariance: matrix.Matrix = []

    def initialize(self, capture_seconds: float, *, surge_speed_mps: float = 0., gyro_yaw_bias_radps: float = 0.,
                   gyro_bias_sigma_radps: float | None = None) -> None:
        """Start a new local frame at the current boat pose. A calibrated bias brings its own sigma."""
        capture_seconds = _time(capture_seconds)
        speed = finite(surge_speed_mps, "surge_speed_mps")
        bias = finite(gyro_yaw_bias_radps, "gyro_yaw_bias_radps")
        config = self.config
        bias_sigma = (config.initial_bias_sigma_radps if gyro_bias_sigma_radps is None
                      else _positive(gyro_bias_sigma_radps, "gyro_bias_sigma_radps"))
        sigmas = (config.initial_position_sigma_m, config.initial_position_sigma_m,
                  config.initial_heading_sigma_rad, config.initial_surge_sigma_mps, bias_sigma)
        self.reset()
        self._state = (0., 0., 0., speed, bias)
        self._covariance = matrix.diagonal([value * value for value in sigmas])
        self._capture_seconds = self._start_seconds = capture_seconds

    def predict(self, capture_seconds: float, gyro_yaw_rate_radps: float, thrust_fraction: float) -> None:
        """Advance using the gyro and applied thrust over the previous interval."""
        capture_seconds = _time(capture_seconds)
        if self._capture_seconds is None:
            raise ValueError("Initialize the EKF before predicting.")
        dt_s = capture_seconds - self._capture_seconds
        if not 0 < dt_s <= self.config.max_predict_step_s:
            raise ValueError("Prediction time must advance within max_predict_step_s.")
        target = self.thrust.target_surge_mps(thrust_fraction)
        predicted, jacobian = predict_model(self._state, finite(gyro_yaw_rate_radps, "gyro_yaw_rate_radps"),
                                           target, dt_s, self.thrust.speed_time_constant_s)
        # F P F^T using the Jacobian's fixed sparsity: rows 0-1 are dense, rows 2-4 are nearly identity.
        (_, _, a02, a03, a04), (_, _, a12, a13, a14) = jacobian[0], jacobian[1]
        decay = jacobian[3][3]
        p0, p1, p2, p3, p4 = self._covariance
        rows = (
            [p0[k] + a02 * p2[k] + a03 * p3[k] + a04 * p4[k] for k in range(5)],
            [p1[k] + a12 * p2[k] + a13 * p3[k] + a14 * p4[k] for k in range(5)],
            [p2[k] - dt_s * p4[k] for k in range(5)],
            [decay * value for value in p3],
            p4,
        )
        covariance = [[m0 + a02 * m2 + a03 * m3 + a04 * m4, m1 + a12 * m2 + a13 * m3 + a14 * m4,
                       m2 - dt_s * m4, decay * m3, m4] for m0, m1, m2, m3, m4 in rows]
        for index, variance_rate in enumerate(self._process_variance):
            covariance[index][index] += variance_rate * dt_s
        self._set_posterior(predicted, covariance)
        self._capture_seconds = capture_seconds

    def snapshot(self) -> tuple:
        """Return an immutable copy of the filter for capture-time rewinds."""
        return (self._capture_seconds, self._start_seconds, self._correction_seconds,
                self._position_correction_seconds, self._state, tuple(tuple(row) for row in self._covariance))

    def restore(self, snapshot: tuple) -> None:
        (self._capture_seconds, self._start_seconds, self._correction_seconds,
         self._position_correction_seconds, self._state, covariance) = snapshot
        self._covariance = [list(row) for row in covariance]

    @property
    def capture_seconds(self) -> float | None:
        return self._capture_seconds

    @property
    def state(self) -> State:
        return self._state

    def _at_epoch(self, capture_seconds: float) -> bool:
        return _time(capture_seconds) == self._capture_seconds

    def update_buoy(self, capture_seconds: float, *, starboard_m: float, ahead_m: float, landmark_m: Point,
                    landmark_sigma_m: float = 0.0) -> bool:
        """Correct from an associated buoy at a known local position.

        landmark_sigma_m is the isotropic 1-sigma of that position. It is added to the
        measurement noise through the landmark Jacobian, so a mapped buoy whose position
        shares the boat's earlier errors does not make the filter overconfident.
        """
        if not self._at_epoch(capture_seconds):
            return False
        starboard = finite(starboard_m, "starboard_m")
        ahead = finite(ahead_m, "ahead_m")
        landmark = (finite(landmark_m[0], "landmark x_m"), finite(landmark_m[1], "landmark y_m"))
        landmark_variance = finite(landmark_sigma_m, "landmark_sigma_m") ** 2
        if landmark_sigma_m < 0 or not isfinite(landmark_variance):
            raise ValueError("landmark_sigma_m must be a nonnegative finite number.")
        distance = hypot(starboard, ahead)
        config = self.config
        expected = buoy_model(self._state, landmark, config.min_buoy_range_m)
        if expected is None or distance < config.min_buoy_range_m:
            return False
        (expected_range, expected_bearing), jacobian = expected
        innovation = [distance - expected_range, wrap_angle(atan2(-starboard, ahead) - expected_bearing)]
        sigmas = [config.buoy_range_sigma(distance), config.buoy_bearing_sigma_rad]
        if distance > config.max_buoy_range_m:
            innovation, jacobian, sigmas = innovation[1:], jacobian[1:], sigmas[1:]
        # The landmark Jacobian is the negative position Jacobian; its sign cancels in J S J^T.
        position = [row[:2] for row in jacobian]
        extra = [[landmark_variance * (a[0] * b[0] + a[1] * b[1]) for b in position] for a in position]
        accepted = self._correct(innovation, jacobian, sigmas, config.buoy_gate_chi2, extra)
        if accepted:
            self._position_correction_seconds = capture_seconds
        return accepted

    def update_boat_map_buoy(self, record: Record, index: int, *, landmark_m: Point) -> bool:
        """Use an associated buoy from a time-aligned perception boat_map record."""
        if record.kind != "boat_map":
            raise ValueError("Expected a boat_map record.")
        if not record.valid or not self._at_epoch(record.capture_seconds):
            return False
        objects = record.data.get("objects")
        if not isinstance(objects, list) or type(index) is not int or not 0 <= index < len(objects):
            raise ValueError("Expected a valid boat_map object index.")
        buoy = objects[index]
        if not isinstance(buoy, dict) or buoy.get("kind") != "buoy":
            return False
        return self.update_buoy(record.capture_seconds, starboard_m=buoy.get("starboard_m"),
                                ahead_m=buoy.get("ahead_m"), landmark_m=landmark_m)

    def update_heading(self, capture_seconds: float, heading_rad: float) -> bool:
        """Correct from an absolute heading expressed relative to the start heading."""
        if not self._at_epoch(capture_seconds):
            return False
        residual = wrap_angle(finite(heading_rad, "heading_rad") - self._state[2])
        return self._correct([residual], [[0., 0., 1., 0., 0.]], [self.config.heading_sigma_rad],
                             self.config.heading_gate_chi2)

    def update_speed(self, capture_seconds: float, surge_speed_mps: float) -> bool:
        """Correct from signed forward speed through the water."""
        if not self._at_epoch(capture_seconds):
            return False
        residual = finite(surge_speed_mps, "surge_speed_mps") - self._state[3]
        return self._correct([residual], [[0., 0., 0., 1., 0.]], [self.config.speed_sigma_mps],
                             self.config.speed_gate_chi2)

    def _correct(self, innovation: list[float], jacobian: matrix.Matrix, sigmas: list[float], gate: float,
                 extra_noise: matrix.Matrix | None = None) -> bool:
        covariance = self._covariance
        pht = matrix.multiply(covariance, matrix.transpose(jacobian))
        innovation_covariance = matrix.multiply(jacobian, pht)
        noise = matrix.diagonal([sigma * sigma for sigma in sigmas])
        if extra_noise is not None:
            noise = [[a + b for a, b in zip(left, right)] for left, right in zip(noise, extra_noise)]
        innovation_covariance = [[a + b for a, b in zip(left, right)]
                                 for left, right in zip(innovation_covariance, noise)]
        factor = matrix.cholesky(matrix.symmetric(innovation_covariance))
        solved = matrix.solve_cholesky(factor, innovation)
        distance2 = sum(a * b for a, b in zip(innovation, solved))
        if not isfinite(distance2) or distance2 > gate:
            return False

        gain = [matrix.solve_cholesky(factor, row) for row in pht]
        delta = [sum(a * b for a, b in zip(row, innovation)) for row in gain]
        x, y, heading, speed, bias = (value + step for value, step in zip(self._state, delta))
        corrected = (x, y, wrap_angle(heading), speed, bias)

        # Joseph form: (I - KH) P (I - KH)^T + K R K^T.
        kh = matrix.multiply(gain, jacobian)
        residual_map = [[float(row == col) - value for col, value in enumerate(line)]
                        for row, line in enumerate(kh)]
        propagated = matrix.multiply(matrix.multiply(residual_map, covariance), matrix.transpose(residual_map))
        added = matrix.multiply(matrix.multiply(gain, noise), matrix.transpose(gain))
        updated = [[a + b for a, b in zip(left, right)] for left, right in zip(propagated, added)]
        self._set_posterior(corrected, updated)
        self._correction_seconds = self._capture_seconds
        return True

    def _set_posterior(self, state: State, covariance: matrix.Matrix) -> None:
        if not all(isfinite(value) for value in state):
            raise ArithmeticError("EKF state must be finite.")
        for row in range(5):
            line = covariance[row]
            for col in range(row):
                line[col] = covariance[col][row] = 0.5 * line[col] + 0.5 * covariance[col][row]
        matrix.cholesky(covariance)
        self._state, self._covariance = state, covariance

    def estimate(self, now_seconds: float) -> LocalEstimate | None:
        """Report uncertainty and freshness at the caller's current capture-clock time."""
        now = _time(now_seconds)
        stamp, start = self._capture_seconds, self._start_seconds
        if stamp is None or start is None:
            return None
        if now < stamp:
            raise ValueError("Estimate query precedes the filter state.")
        covariance = self._covariance
        xx, xy, yy = covariance[0][0], covariance[0][1], covariance[1][1]
        position_sigma = sqrt(0.5 * xx + 0.5 * yy + hypot(0.5 * (xx - yy), xy))
        heading_sigma = sqrt(covariance[2][2])
        prediction_age = now - stamp
        last_correction = self._correction_seconds
        last_position = self._position_correction_seconds
        position_reference = start if last_position is None else last_position
        config = self.config
        valid = (prediction_age <= config.max_prediction_age_s
                 and now - position_reference <= config.max_position_correction_age_s
                 and position_sigma <= config.max_position_sigma_m
                 and heading_sigma <= config.max_heading_sigma_rad)
        return LocalEstimate(stamp, self._state, tuple(tuple(row) for row in covariance), valid, position_sigma,
                             heading_sigma, prediction_age, None if last_correction is None else now - last_correction,
                             None if last_position is None else now - last_position)
