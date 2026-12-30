"""Lightweight pure-pyserial reader for Zhongling 7-axis leader arm (zero lerobot/torch deps).

Reads the exact same `teleop:` section from `src/zekeep_teleop/configs/zhongling_b601_teleop.yaml`
and reproduces the same startup zero check, deadband, PWM->degree mapping, exponential smoothing,
and per-step / velocity clamping as `ZhonglingLeader`.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import logging
import math
import re
import threading
import time

logger = logging.getLogger(__name__)
PWM_PATTERN = re.compile(r"#(?P<id>\d{3})P(?P<pwm>\d{4})!")

DEFAULT_JOINT_NAMES: tuple[str, ...] = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_yaw",
    "wrist_roll",
    "gripper",
)
DEFAULT_SOURCE_RANGES_RAD: tuple[tuple[float, float], ...] = ((-3.14, 3.14),) * 7
DEFAULT_PWM_RANGES: tuple[tuple[int, int, int], ...] = (
    (500, 1500, 2500),
    (500, 1500, 2500),
    (500, 1500, 2500),
    (500, 1500, 2500),
    (500, 1500, 2500),
    (500, 1500, 2500),
    (1300, 1500, 2500),
)
DEFAULT_JOINT_RANGES_DEG: tuple[tuple[float, float], ...] = tuple(
    (math.degrees(lo), math.degrees(hi))
    for lo, hi in (
        (-2.61, 2.61),
        (0.0, 3.70),
        (0.0, 3.70),
        (-1.57, 1.57),
        (-1.57, 1.57),
        (-1.57, 1.57),
        (-1.30, 0.0),
    )
)


@dataclass
class ZhonglingSerialConfig:
    port: str
    baudrate: int = 115200
    servo_ids: list[int] = field(default_factory=lambda: list(range(1, 8)))
    joint_names: list[str] = field(default_factory=lambda: list(DEFAULT_JOINT_NAMES))
    source_ranges_rad: list[tuple[float, float]] = field(default_factory=lambda: list(DEFAULT_SOURCE_RANGES_RAD))
    joint_ranges_deg: list[tuple[float, float]] = field(default_factory=lambda: list(DEFAULT_JOINT_RANGES_DEG))
    joint_directions: list[int] = field(default_factory=lambda: [1] * 7)
    joint_degrees_per_pwm: list[float | None] = field(default_factory=lambda: [None] * 7)
    pwm_ranges: list[tuple[int, int, int]] = field(default_factory=lambda: list(DEFAULT_PWM_RANGES))
    zero_deadband_pwm: int = 10
    serial_timeout_s: float = 0.02
    response_wait_s: float = 0.0
    torque_release_wait_s: float = 0.008
    command_terminator: str = "\r\n"
    release_torque_on_connect: bool = True
    startup_zero_check_ids: list[int] = field(default_factory=list)
    startup_zero_tolerance_pwm: int = 50
    use_startup_pose_as_zero: bool = False
    use_background_read: bool = False
    background_read_interval_s: float = 0.0
    start_from_zero: bool = True
    smoothing_time_constant_s: float = 0.0
    max_step_deg: float | None = 5.0
    max_velocity_deg_s: float | None = None
    max_consecutive_read_failures: int = 5

    @classmethod
    def from_yaml_dict(cls, raw: dict) -> "ZhonglingSerialConfig":
        valid = {f for f in cls.__dataclass_fields__}
        filtered = {k: v for k, v in raw.items() if k in valid}
        if "pwm_ranges" in filtered:
            filtered["pwm_ranges"] = [tuple(x) for x in filtered["pwm_ranges"]]
        if "joint_ranges_deg" in filtered:
            filtered["joint_ranges_deg"] = [tuple(x) for x in filtered["joint_ranges_deg"]]
        if "source_ranges_rad" in filtered:
            filtered["source_ranges_rad"] = [tuple(x) for x in filtered["source_ranges_rad"]]
        return cls(**filtered)


class ZhonglingSerialLeader:
    """Standalone pyserial Zhongling 7-axis leader reader."""

    def __init__(self, config: ZhonglingSerialConfig):
        self.config = config
        self._serial = None
        self._last_action: list[float] | None = None
        self._last_action_time: float | None = None
        self._read_failures = [0] * len(config.servo_ids)
        self._startup_pwm_centers: list[int] | None = None
        self._latest_targets: list[float] | None = None
        self._background_error: Exception | None = None
        self._background_lock = threading.Lock()
        self._background_stop = threading.Event()
        self._background_thread: threading.Thread | None = None

    @property
    def is_connected(self) -> bool:
        return self._serial is not None and bool(getattr(self._serial, "is_open", True))

    def connect(self) -> None:
        if self.is_connected:
            return
        import serial

        self._serial = serial.Serial(
            self.config.port,
            self.config.baudrate,
            timeout=self.config.serial_timeout_s,
        )
        try:
            if self.config.release_torque_on_connect:
                for servo_id in self.config.servo_ids:
                    self._send_command(f"#{servo_id:03d}PULK!", expect_response=False)
                    time.sleep(self.config.torque_release_wait_s)
            startup_pwms = self._read_startup_frame()
            if self.config.use_startup_pose_as_zero:
                self._set_startup_pwm_centers(startup_pwms)
            initial = [self._pwm_to_target(pwm, i) for i, pwm in enumerate(startup_pwms)]
        except Exception:
            self._serial.close()
            self._serial = None
            self._startup_pwm_centers = None
            raise

        self._last_action = [0.0] * len(initial) if self.config.start_from_zero else initial
        self._last_action_time = None
        self._latest_targets = initial
        self._read_failures = [0] * len(self.config.servo_ids)
        if self.config.use_background_read:
            self._background_stop.clear()
            self._background_error = None
            self._background_thread = threading.Thread(target=self._background_read_loop, daemon=True)
            self._background_thread.start()

    def _background_read_loop(self) -> None:
        while not self._background_stop.is_set():
            try:
                targets = self._read_targets(require_all=False)
            except Exception as exc:
                if not self._background_stop.is_set():
                    with self._background_lock:
                        self._background_error = exc
                return
            with self._background_lock:
                self._latest_targets = targets
            if self.config.background_read_interval_s > 0:
                self._background_stop.wait(self.config.background_read_interval_s)

    def _get_latest_targets(self) -> list[float]:
        with self._background_lock:
            if self._background_error is not None:
                raise ConnectionError("Zhongling background reader stopped") from self._background_error
            if self._latest_targets is None:
                raise ConnectionError("Zhongling background reader has no valid frame")
            return self._latest_targets.copy()

    @staticmethod
    def parse_pwm(response: str, expected_servo_id: int | None = None) -> int | None:
        for match in PWM_PATTERN.finditer(response):
            if expected_servo_id is None or int(match.group("id")) == expected_servo_id:
                return int(match.group("pwm"))
        return None

    def _send_command(self, command: str, *, expect_response: bool = True) -> str:
        if self._serial is None:
            raise RuntimeError("Serial port is not open")
        self._serial.reset_input_buffer()
        payload = f"{command}{self.config.command_terminator}".encode("ascii")
        self._serial.write(payload)
        self._serial.flush()
        if self.config.response_wait_s > 0:
            time.sleep(self.config.response_wait_s)
        if not expect_response:
            return ""
        response = self._serial.read_until(b"!") + self._serial.read_all()
        return response.decode("ascii", errors="ignore")

    def _read_pwm(self, servo_id: int) -> int | None:
        return self.parse_pwm(self._send_command(f"#{servo_id:03d}PRAD!"), expected_servo_id=servo_id)

    def _read_startup_frame(self) -> list[int]:
        pwms: list[int] = []
        for idx, servo_id in enumerate(self.config.servo_ids):
            pwm = self._read_pwm(servo_id)
            if pwm is None:
                raise ConnectionError(f"No valid PRAD response from Zhongling servo ID {servo_id:03d}")
            if servo_id in self.config.startup_zero_check_ids:
                configured_center = self.config.pwm_ranges[idx][1]
                if abs(pwm - configured_center) > self.config.startup_zero_tolerance_pwm:
                    raise ConnectionError(
                        f"Zhongling servo ID {servo_id:03d} is not at startup zero: "
                        f"PWM {pwm}, expected {configured_center} (±{self.config.startup_zero_tolerance_pwm})"
                    )
            self._read_failures[idx] = 0
            pwms.append(pwm)
        return pwms

    def _set_startup_pwm_centers(self, pwms: list[int]) -> None:
        for idx, (servo_id, pwm) in enumerate(zip(self.config.servo_ids, pwms)):
            pwm_min, _, pwm_max = self.config.pwm_ranges[idx]
            margin = self.config.zero_deadband_pwm + 1
            if not pwm_min + margin <= pwm <= pwm_max - margin:
                raise ConnectionError(
                    f"Zhongling servo ID {servo_id:03d} startup PWM {pwm} too close to [{pwm_min}, {pwm_max}]"
                )
        self._startup_pwm_centers = pwms.copy()

    def _pwm_to_target(self, pwm: int, index: int) -> float:
        pwm_min, configured_center, pwm_max = self.config.pwm_ranges[index]
        pwm_center = self._startup_pwm_centers[index] if self._startup_pwm_centers is not None else configured_center
        pwm = min(pwm_max, max(pwm_min, pwm))
        offset = pwm - pwm_center
        if abs(offset) <= self.config.zero_deadband_pwm:
            return 0.0

        degrees_per_pwm = self.config.joint_degrees_per_pwm[index]
        if degrees_per_pwm is not None:
            effective = abs(offset) - self.config.zero_deadband_pwm
            target = effective * degrees_per_pwm * (1 if offset > 0 else -1) * self.config.joint_directions[index]
            lo, hi = self.config.joint_ranges_deg[index]
            return min(hi, max(lo, target))

        source_min, source_max = self.config.source_ranges_rad[index]
        if offset < 0:
            frac = (-offset - self.config.zero_deadband_pwm) / (pwm_center - pwm_min - self.config.zero_deadband_pwm)
            source_value = source_min * frac
        else:
            frac = (offset - self.config.zero_deadband_pwm) / (pwm_max - pwm_center - self.config.zero_deadband_pwm)
            source_value = source_max * frac

        source_value *= self.config.joint_directions[index]
        lo, hi = self.config.joint_ranges_deg[index]
        if source_value < 0:
            return lo * min(1.0, source_value / source_min)
        return hi * min(1.0, source_value / source_max)

    def _read_targets(self, require_all: bool) -> list[float]:
        targets: list[float] = []
        for idx, servo_id in enumerate(self.config.servo_ids):
            pwm = self._read_pwm(servo_id)
            if pwm is None:
                self._read_failures[idx] += 1
                if require_all or self._last_action is None:
                    raise ConnectionError(f"No valid PRAD response from Zhongling servo ID {servo_id:03d}")
                if self._read_failures[idx] >= self.config.max_consecutive_read_failures:
                    raise ConnectionError(
                        f"Zhongling servo ID {servo_id:03d} failed {self._read_failures[idx]} consecutive reads"
                    )
                targets.append(self._last_action[idx])
                continue
            self._read_failures[idx] = 0
            targets.append(self._pwm_to_target(pwm, idx))
        return targets

    def get_action(self) -> dict[str, float]:
        if not self.is_connected:
            raise RuntimeError("ZhonglingSerialLeader is not connected")
        now = time.perf_counter()
        targets = (
            self._get_latest_targets()
            if self.config.use_background_read
            else self._read_targets(require_all=False)
        )
        elapsed_s = 1 / 30 if self._last_action_time is None else max(0.0, now - self._last_action_time)
        if self._last_action is not None and self.config.smoothing_time_constant_s > 0:
            alpha = -math.expm1(-elapsed_s / self.config.smoothing_time_constant_s)
            targets = [prev + alpha * (tgt - prev) for tgt, prev in zip(targets, self._last_action)]
        limit = self.config.max_step_deg
        if self.config.max_velocity_deg_s is not None:
            vel_limit = self.config.max_velocity_deg_s * elapsed_s
            limit = vel_limit if limit is None else min(limit, vel_limit)
        if self._last_action is not None and limit is not None:
            targets = [prev + min(limit, max(-limit, tgt - prev)) for tgt, prev in zip(targets, self._last_action)]
        self._last_action = targets
        self._last_action_time = now
        return {f"{joint}.pos": tgt for joint, tgt in zip(self.config.joint_names, targets)}

    def disconnect(self) -> None:
        self._background_stop.set()
        if self._background_thread is not None:
            self._background_thread.join(timeout=2.0)
            self._background_thread = None
        if self._serial is not None:
            self._serial.close()
            self._serial = None
        self._startup_pwm_centers = None
        self._latest_targets = None
        self._last_action_time = None
