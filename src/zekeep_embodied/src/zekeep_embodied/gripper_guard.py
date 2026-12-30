"""Continuous MIT stall-detection and torque-clamping guard for Zekeeparm gripper.

Reuses the calibrated `gripper.position_limits` and `gripper.grasp` profile in
`src/zekeep_bringup/config/zekeep_hardware.yaml` so pure-SDK teleop, HDF5 replay,
ALOHA ACT inference, and OpenPI inference all detect contact/stall and stop
applying extra closing force instead of crushing objects.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import time

import numpy as np
import yaml

WORKSPACE_ROOT = Path(__file__).resolve().parents[4]
DEFAULT_HARDWARE_YAML = WORKSPACE_ROOT / "src" / "zekeep_bringup" / "config" / "zekeep_hardware.yaml"


@dataclass(frozen=True)
class GripperGuardConfig:
    open_position: float = 1.30
    close_position: float = 0.0
    closing_torque: float = 1.0
    hold_torque: float = 0.30
    max_torque: float = 1.5
    stall_velocity_rad_s: float = 0.05
    contact_torque: float = 0.10
    hard_stop_margin_rad: float = 0.05
    kp_move: float = 5.0
    kd_move: float = 1.0
    closing_error_threshold_rad: float = 0.06
    release_margin_rad: float = 0.02
    stall_confirm_s: float = 0.12


@dataclass(frozen=True)
class GripperMitCommand:
    position: float
    velocity: float
    kp: float
    kd: float
    torque: float
    state: str


def load_gripper_guard_config(hardware_yaml: str | Path | None = None) -> GripperGuardConfig:
    """Load calibrated gripper stall/torque limits from zekeep_hardware.yaml."""
    path = Path(hardware_yaml) if hardware_yaml is not None else DEFAULT_HARDWARE_YAML
    if not path.is_file():
        return GripperGuardConfig()
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    model = data.get("default_model")
    overrides = ((data.get("models") or {}).get(model) or {}).get("overrides") or {}
    gripper = overrides.get("gripper") or {}
    limits = gripper.get("position_limits") or {}
    grasp = gripper.get("grasp") or {}
    return GripperGuardConfig(
        open_position=float(limits.get("open", 1.30)),
        close_position=float(limits.get("close", 0.0)),
        closing_torque=float(grasp.get("closing_torque", 1.0)),
        hold_torque=float(grasp.get("hold_torque", 0.30)),
        max_torque=float(grasp.get("max_torque", 1.5)),
        stall_velocity_rad_s=float(grasp.get("stall_velocity_rad_s", 0.05)),
        contact_torque=float(grasp.get("contact_torque", 0.10)),
        hard_stop_margin_rad=float(grasp.get("hard_stop_margin_rad", 0.05)),
        kp_move=float(grasp.get("kp_move", 5.0)),
        kd_move=float(grasp.get("kd_move", 1.0)),
    )


def _is_transient_feedback_error(exc: BaseException) -> bool:
    msg = str(exc).lower()
    return "stale motor feedback" in msg or "no motor feedback" in msg


def _drain_controllers(obj) -> None:
    ctrl_map = getattr(obj, "_cm", None) or getattr(obj, "_ctrl_map", None) or {}
    for ctrl in ctrl_map.values():
        poll = getattr(ctrl, "poll_feedback_once", None)
        if callable(poll):
            try:
                poll()
            except Exception:
                pass


def read_arm_state_fresh(
    arm,
    *,
    timeout_s: float = 0.25,
    poll_interval_s: float = 0.003,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Read `arm.get_state()` retrying transient Damiao async USB-CAN reply lag."""
    deadline = time.monotonic() + max(0.0, float(timeout_s))
    while True:
        try:
            pos, vel, torq = arm.get_state()
            return (
                np.asarray(pos, dtype=np.float64),
                np.asarray(vel, dtype=np.float64),
                np.asarray(torq, dtype=np.float64),
            )
        except RuntimeError as exc:
            if not _is_transient_feedback_error(exc) or time.monotonic() >= deadline:
                raise
            _drain_controllers(arm)
            time.sleep(poll_interval_s)


class GripperStallGuard:
    """Continuous MIT gripper controller with torque cap and stall-hold latch.

    Behavior:
      1. Closing lead is capped by `closing_torque / kp_move` so even sudden target
         jumps never exceed `closing_torque`.
      2. When commanding further closed and feedback shows stall
         (`|vel| <= stall_velocity_rad_s` and `|torque| >= contact_torque`), latches
         `contact_position` and switches to gentle `hold_torque` (or `0.0` at the
         empty closed hard stop), ignoring deeper closing commands.
      3. Once the incoming target opens past `contact_position + release_margin_rad`,
         immediately unlatches and tracks open freely.
    """

    def __init__(self, config: GripperGuardConfig | None = None) -> None:
        self.config = config or GripperGuardConfig()
        self._lo, self._hi = sorted((self.config.close_position, self.config.open_position))
        self._closing_sign = math.copysign(1.0, self.config.close_position - self.config.open_position)
        self._latched_pos: float | None = None
        self._latched_empty: bool = False
        self._stall_since: float | None = None
        self._was_closing: bool = False
        self._seen_fresh_feedback: bool = False
        self._last_feedback: tuple[float, float, float] | None = None

    @classmethod
    def from_hardware_yaml(cls, hardware_yaml: str | Path | None = None) -> "GripperStallGuard":
        return cls(load_gripper_guard_config(hardware_yaml))

    @property
    def is_latched(self) -> bool:
        return self._latched_pos is not None

    @property
    def latched_position(self) -> float | None:
        return self._latched_pos

    @property
    def last_feedback(self) -> tuple[float, float, float] | None:
        return self._last_feedback

    def _unlatch(self) -> None:
        self._latched_pos = None
        self._latched_empty = False
        self._stall_since = None
        self._was_closing = False

    def reset(self) -> None:
        self._unlatch()
        self._seen_fresh_feedback = False
        self._last_feedback = None

    def configure_arm(self, arm) -> bool:
        """Switch arm.gripper to MIT mode using calibrated kp_move / kd_move gains."""
        if not getattr(arm, "has_gripper", False):
            return True
        self.reset()
        kp = np.array([self.config.kp_move], dtype=np.float64)
        kd = np.array([self.config.kd_move], dtype=np.float64)
        try:
            return bool(arm.gripper.mode_mit(kp=kp, kd=kd))
        except TypeError:
            return bool(arm.gripper.mode_mit())

    def compute(
        self,
        target_rad: float,
        *,
        position: float,
        velocity: float,
        torque: float,
        now: float | None = None,
    ) -> GripperMitCommand:
        cfg = self.config
        target = float(np.clip(float(target_rad), self._lo, self._hi))
        pos = float(np.clip(float(position), self._lo, self._hi))
        vel = float(velocity)
        torq = float(torque)
        ts = time.monotonic() if now is None else float(now)

        if self._latched_pos is not None:
            opening_delta = (target - self._latched_pos) * (-self._closing_sign)
            if opening_delta >= cfg.release_margin_rad:
                self._unlatch()
            else:
                hold_tau = 0.0 if self._latched_empty else self._closing_sign * min(cfg.hold_torque, cfg.max_torque)
                return GripperMitCommand(
                    position=self._latched_pos,
                    velocity=0.0,
                    kp=cfg.kp_move,
                    kd=cfg.kd_move,
                    torque=hold_tau,
                    state="empty" if self._latched_empty else "holding",
                )

        closing_delta = (target - pos) * self._closing_sign
        is_closing_cmd = closing_delta >= cfg.closing_error_threshold_rad
        # Never latch on the very first closing tick before the motor has received a closing command
        # and had time to overcome static friction (prevents instant false-latch at open stop).
        stalled = (
            self._was_closing
            and is_closing_cmd
            and abs(vel) <= cfg.stall_velocity_rad_s
            and abs(torq) >= cfg.contact_torque
        )
        if stalled:
            if self._stall_since is None:
                self._stall_since = ts
            if ts - self._stall_since >= cfg.stall_confirm_s:
                at_hard_stop = abs(pos - cfg.close_position) <= cfg.hard_stop_margin_rad
                self._latched_pos = cfg.close_position if at_hard_stop else pos
                self._latched_empty = at_hard_stop
                hold_tau = 0.0 if at_hard_stop else self._closing_sign * min(cfg.hold_torque, cfg.max_torque)
                return GripperMitCommand(
                    position=self._latched_pos,
                    velocity=0.0,
                    kp=cfg.kp_move,
                    kd=cfg.kd_move,
                    torque=hold_tau,
                    state="empty" if at_hard_stop else "holding",
                )
        else:
            self._stall_since = None
        self._was_closing = is_closing_cmd

        cmd_pos = target
        if closing_delta > 0.0 and cfg.kp_move > 0.0:
            max_lead = min(cfg.closing_torque, cfg.max_torque) / cfg.kp_move
            if closing_delta > max_lead:
                cmd_pos = float(np.clip(pos + self._closing_sign * max_lead, self._lo, self._hi))

        return GripperMitCommand(
            position=cmd_pos,
            velocity=0.0,
            kp=cfg.kp_move,
            kd=cfg.kd_move,
            torque=0.0,
            state="moving",
        )

    def _read_feedback(
        self,
        arm,
        *,
        timeout_s: float | None = None,
        poll_interval_s: float = 0.003,
    ) -> tuple[float, float, float] | None:
        wait_s = (0.50 if not self._seen_fresh_feedback else 0.12) if timeout_s is None else float(timeout_s)
        deadline = time.monotonic() + max(0.0, wait_s)
        gripper = getattr(arm, "gripper", None)
        read_fb = getattr(gripper, "_read_feedback", None)
        if callable(read_fb):
            # Damiao replies are async and may sit behind 6 arm frames in the USB-CAN RX queue.
            _drain_controllers(gripper)
            try:
                states = read_fb(request_feedback=False)
                if states:
                    st = states[0]
                    self._seen_fresh_feedback = True
                    return float(st.pos), float(st.vel), float(st.torq)
            except RuntimeError as exc:
                if not _is_transient_feedback_error(exc):
                    raise

            while True:
                try:
                    states = read_fb(request_feedback=True)
                    if states:
                        st = states[0]
                        self._seen_fresh_feedback = True
                        return float(st.pos), float(st.vel), float(st.torq)
                    return None
                except RuntimeError as exc:
                    if not _is_transient_feedback_error(exc) or time.monotonic() >= deadline:
                        raise
                    time.sleep(poll_interval_s)
                    _drain_controllers(gripper)
                    try:
                        states = read_fb(request_feedback=False)
                        if states:
                            st = states[0]
                            self._seen_fresh_feedback = True
                            return float(st.pos), float(st.vel), float(st.torq)
                    except RuntimeError as inner_exc:
                        if not _is_transient_feedback_error(inner_exc):
                            raise
                    time.sleep(poll_interval_s)

        get_state = getattr(arm, "get_state", None)
        if callable(get_state):
            pos, vel, torq = read_arm_state_fresh(arm, timeout_s=wait_s, poll_interval_s=poll_interval_s)
            if len(pos) >= 7:
                self._seen_fresh_feedback = True
                return float(pos[6]), float(vel[6]), float(torq[6])
        return None

    def send(
        self,
        arm,
        target_rad: float,
        *,
        feedback: tuple[float, float, float] | None = None,
        now: float | None = None,
    ) -> GripperMitCommand:
        """Compute stall-protected MIT command and send it to `arm.gripper`."""
        cfg = self.config
        if feedback is None:
            feedback = self._read_feedback(arm)
        if feedback is not None:
            self._last_feedback = feedback
        if feedback is None:
            clipped = float(np.clip(float(target_rad), self._lo, self._hi))
            cmd = GripperMitCommand(
                position=clipped,
                velocity=0.0,
                kp=cfg.kp_move,
                kd=cfg.kd_move,
                torque=0.0,
                state="open_loop",
            )
        else:
            cmd = self.compute(
                target_rad,
                position=feedback[0],
                velocity=feedback[1],
                torque=feedback[2],
                now=now,
            )

        if getattr(arm, "has_gripper", False):
            pos_arr = np.array([cmd.position], dtype=np.float64)
            vel_arr = np.array([cmd.velocity], dtype=np.float64)
            kp_arr = np.array([cmd.kp], dtype=np.float64)
            kd_arr = np.array([cmd.kd], dtype=np.float64)
            tau_arr = np.array([cmd.torque], dtype=np.float64)
            try:
                arm.gripper.send_mit(pos_arr, vel=vel_arr, kp=kp_arr, kd=kd_arr, tau=tau_arr)
            except TypeError:
                arm.gripper.send_mit(pos_arr)
        return cmd
