"""Gyro bias from the quiet seconds before a mission starts.

When the hull is not turning, the ZED gyro reads its own bias. Pilot and the ROS
nodes feed every gyro sample to a GyroCalibrator while the drive is neutral. At
mission start, the rate measured over the last quiet window becomes the EKF's
starting bias, so the heading does not drift by bias times mission time while
the buoys are being mapped.

A floating hull can still turn a little while it waits, and the gyro cannot tell
that turn from bias. The measurement therefore carries yaw_allowance / span of
extra uncertainty and is fused with the EKF's bias prior. When the prior cannot
explain the rate, the hull was turning and the calibration is refused.
"""

from collections import deque
from dataclasses import dataclass
import math

from roboat.autonomy.goto import finite


BLOCK_S = 0.25  # The heading integral is kept at each block end.
SETTLE_S = 3.0  # Turning dies out within this after the drive goes neutral (Gazebo yaw lag ~1 s).
MAX_GAP_S = 0.15  # As LocalState: a longer device-clock gap is a missing interval.
MAX_AGE_S = 0.5  # The window must end within this of the start.
KEEP_S = 120.0
GATE_CHI2 = 10.827566171  # Two-sided 0.1 %: the rate is inconsistent with the bias prior.


@dataclass(frozen=True)
class GyroCalibration:
    """Starting gyro bias in the EKF's convention (counterclockwise rad/s)."""

    accepted: bool
    reason: str | None
    span_s: float = 0.0
    samples: int = 0
    mean_radps: float | None = None  # The window's measured rate, before fusion with the prior.
    bias_radps: float | None = None
    sigma_radps: float | None = None
    stream: tuple | None = None  # (run_id, source, revision) of the gyro stream.
    sequences: tuple | None = None  # First and last sample sequence in the window.

    def evidence(self):
        def dps(value):
            return None if value is None else round(math.degrees(value), 5)
        return {"accepted": self.accepted, "reason": self.reason, "span_s": round(self.span_s, 2),
                "samples": self.samples, "measured_ccw_dps": dps(self.mean_radps), "bias_ccw_dps": dps(self.bias_radps),
                "sigma_dps": dps(self.sigma_radps), "source": self.stream[1] if self.stream else None,
                "sequences": list(self.sequences) if self.sequences else None}


def refused(reason, **details):
    return GyroCalibration(False, reason, **details)


class GyroCalibrator:
    """Integrates zed_yaw records into heading at each block end. Single writer; bounded memory.

    The bias is the least-squares slope of that heading over the window. Wave yaw is periodic, so
    it cancels in the slope far better than in a mean of rate blocks, and the heading residuals
    bound what is left of it.
    """

    def __init__(self):
        self.settle_until = -math.inf
        self.identity = None
        self.last = None  # (sequence, device seconds, capture seconds) of the newest sample.
        self.heading = 0.0  # Integrated counterclockwise radians since the window started.
        self.blocks = deque()  # [first capture, last capture, heading at last capture, samples, first seq, last seq]

    @property
    def source(self):
        return None if self.identity is None else self.identity[1]

    @property
    def after(self):
        """The newest sample as read_zed_yaw_batch's after=(stream, sequence)."""
        return None if self.last is None else (self.identity[0], self.last[0])

    def quiet_s(self, now):
        """Seconds of usable quiet gyro ending near now."""
        if not self.blocks or now - self.blocks[-1][1] > MAX_AGE_S:
            return 0.0
        return self.blocks[-1][1] - self.blocks[0][0]

    def moving(self, capture):
        """The drive is not neutral at capture: start over once the hull settles."""
        self.blocks.clear()
        self.settle_until = max(self.settle_until, capture + SETTLE_S)

    def add(self, record):
        if record.kind != "zed_yaw":
            return False
        identity = (record.run_id, record.source, record.revision)
        if self.last is not None and identity == self.identity and record.sequence <= self.last[0]:
            return False  # Already read.
        rate = record.data.get("yaw_rate_dps")
        device = record.data.get("device_seconds", record.capture_seconds)
        if not record.valid or not finite(rate) or abs(rate) > 360 or not finite(device):
            self.blocks.clear()
            self.identity = self.last = None
            return False
        previous = self.last
        contiguous = (previous is not None and identity == self.identity and record.sequence == previous[0] + 1
                      and 0 < device - previous[1] <= MAX_GAP_S and record.capture_seconds >= previous[2])
        self.identity, self.last = identity, (record.sequence, device, record.capture_seconds)
        capture = record.capture_seconds
        if not contiguous or capture < self.settle_until:
            self.blocks.clear()
            return False
        # Records are clockwise-positive; the EKF is counterclockwise.
        self.heading += -math.radians(rate) * (device - previous[1])
        block = self.blocks[-1] if self.blocks else None
        if block is None or capture - block[0] >= BLOCK_S:
            self.blocks.append([capture, capture, self.heading, 1, record.sequence, record.sequence])
        else:
            block[1], block[2], block[3], block[5] = capture, self.heading, block[3] + 1, record.sequence
        while self.blocks and capture - self.blocks[0][0] > KEEP_S:
            self.blocks.popleft()
        return True

    def result(self, started, config):
        """The calibration for a mission starting at started, under an EkfConfig."""
        window = config.gyro_calibration_window_s
        blocks = [block for block in self.blocks if block[0] >= started - window and block[1] <= started]
        if not blocks or started - blocks[-1][1] > MAX_AGE_S:
            return refused("No quiet gyro samples just before the start.")
        span = blocks[-1][1] - blocks[0][0]
        details = {"span_s": span, "samples": sum(block[3] for block in blocks), "stream": self.identity,
                   "sequences": (blocks[0][4], blocks[-1][5])}
        if span < config.gyro_calibration_min_s:
            return refused(f"Only {span:.1f} s of quiet gyro before the start; "
                           f"{config.gyro_calibration_min_s:g} s are needed.", **details)
        times = [block[1] - blocks[0][1] for block in blocks]
        headings = [block[2] for block in blocks]
        t_mean, h_mean = sum(times) / len(times), sum(headings) / len(headings)
        spread = sum((t - t_mean) ** 2 for t in times)
        rate = sum((t - t_mean) * (h - h_mean) for t, h in zip(times, headings)) / spread
        residual = math.sqrt(sum((h - h_mean - rate * (t - t_mean)) ** 2 for t, h in zip(times, headings))
                             / max(1, len(times) - 2))
        # Bounded heading wobble moves the slope by at most about twice its size over the span. A slow
        # turn of the hull is indistinguishable from bias, so the allowance covers it.
        measured = math.hypot(2 * residual, config.gyro_calibration_yaw_allowance_rad) / span
        prior = config.initial_bias_sigma_radps
        if rate * rate / (measured * measured + prior * prior) > GATE_CHI2:
            return refused(f"The hull turned before the start: the gyro read {math.degrees(rate):.3f} deg/s.",
                           mean_radps=rate, **details)
        variance = 1 / (1 / (prior * prior) + 1 / (measured * measured))
        return GyroCalibration(True, None, mean_radps=rate, bias_radps=variance * rate / (measured * measured),
                               sigma_radps=math.sqrt(variance), **details)
