"""Standalone gravity compensation for supervised hand guiding of the ZK-XM115."""

from threading import Event, Lock, Thread
from time import monotonic, sleep

from motorbridge import Motor
import numpy as np

from ..dynamics import compute_generalized_gravity
from ..kinematics import load_robot_model


_MAX_FEEDBACK_AGE = .05


class GravityCompensation:
    """Own the arm connection and run compliant MIT control until stopped.

    Start and stop with the arm supported and the gripper unloaded. Keep
    independent support available throughout the test because faults may
    disable the motors in place. Joint positions remain subject to model limits.
    """

    def __init__(self, arm, *, on_sample=None):
        self._arm = arm
        self._on_sample = on_sample
        group = arm.groups.get("arm")
        names = [f"joint{i}" for i in range(1, 7)]
        if (group is None or group.joint_names != names
                or [(cfg.vendor, cfg.model, cfg.model_direction) for cfg in group._jcfgs]
                != [("damiao", "4340P", -1)] * 3 + [("damiao", "4310", -1)] * 3):
            raise ValueError("拖动控制器要求桌面 ZK-XM115 六轴配置")
        if getattr(arm, "_rebot_joint_mapping_installed", False):
            raise ValueError("拖动控制器要求独占原始电机坐标")
        self._model = load_robot_model()
        if self._model.nq != 6 or list(self._model.names)[1:] != names:
            raise ValueError("拖动控制器的六轴模型与配置不一致")
        self._data = self._model.createData()
        self._lock = Lock()
        self._ready = Event()
        self._finished = Event()
        self._stop_requested = False
        self._disable_verified = False
        self._started = False
        self._thread = None
        self._error = None

    @property
    def active(self) -> bool:
        """True after the startup transition and while the arm is drag-ready."""
        return self._started and not self._stop_requested and self._ready.is_set()

    @property
    def disable_verified(self) -> bool:
        """True after all six drives reported disabled during the last shutdown."""
        return self._disable_verified

    def start(self) -> None:
        """Connect, run preflight and wait until the controller is drag-ready."""
        with self._lock:
            if self._thread is not None and not self._finished.is_set():
                if self.active:
                    return
                raise RuntimeError("拖动控制器正在启动或退出")
            if self._arm.connected or self._arm.control_loop_active:
                raise RuntimeError("拖动控制器需要独占未连接的 SDK 实例")
            if not hasattr(Motor, "get_state_snapshot"):
                raise RuntimeError("拖动需要支持反馈时间戳和序号的 MotorBridge（已验证 0.6.1）")
            if self._thread is not None:
                self._stop_requested = False
            self._ready.clear()
            self._finished.clear()
            self._disable_verified = False
            self._started = False
            self._error = None
            self._thread = Thread(target=self._run, name="gravity-compensation", daemon=True)
            self._thread.start()
        try:
            if not self._ready.wait(timeout=15):
                raise TimeoutError("等待拖动模式就绪超时")
            self._raise_error()
            if not self.active:
                raise InterruptedError("拖动控制器在启动时退出")
        except BaseException:
            self.stop()
            raise

    def wait(self, timeout=None) -> bool:
        """Wait for shutdown, raise any control error and return false on timeout."""
        # A signal can interrupt Thread.join on Python 3.10 before cleanup.
        if self._thread is not None and not self._finished.wait(timeout):
            return False
        self._raise_error()
        return True

    def request_stop(self) -> None:
        """Request shutdown without blocking, including from a signal handler."""
        self._stop_requested = True

    def stop(self) -> None:
        """Stop and verify motor disable without commanding a return pose."""
        with self._lock:
            self.request_stop()
            if not self.wait(timeout=5):
                raise TimeoutError("无法确认拖动已退出，请按现场急停流程处理")

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, *args):
        try:
            self.stop()
        except Exception as exc:
            if exc is not args[1]:
                raise

    def _raise_error(self):
        if self._error is not None:
            raise self._error

    def _run(self):
        arm = self._arm
        enabled = []
        owns_connection = False
        try:
            if self._stop_requested:
                return
            arm.connect()
            owns_connection = True
            self._guide(enabled)
        except Exception as exc:
            self._error = exc
        finally:
            try:
                if enabled:
                    motors = [arm._motor_map[name] for name in arm.arm.joint_names]
                    self._disable_arm(motors)
                    self._disable_verified = True
            except Exception as exc:
                self._record_shutdown_error(exc)
            finally:
                try:
                    if owns_connection:
                        errors = arm._close_handles()
                        arm._connected = False
                        if errors:
                            self._record_shutdown_error(RuntimeError("；".join(errors)))
                except Exception as exc:
                    self._record_shutdown_error(exc)
                finally:
                    self._started = False
                    self._ready.set()
                    self._finished.set()

    def _record_shutdown_error(self, error):
        error.__cause__ = self._error
        self._error = error

    def _disable_arm(self, motors):
        for _ in range(3):
            failed = []
            for name, motor in zip(self._arm.arm.joint_names, motors, strict=True):
                try:
                    motor.disable()
                except Exception as exc:
                    failed.append(f"{name}: {exc}")
            try:
                previous = [motor.get_state_snapshot() for motor in motors]
                sequences = [sample.feedback_sequence if sample is not None else None
                             for sample in previous]
                for _ in range(3):
                    samples = self._read_samples(motors, sequences, attempts=5)
                    codes = [sample.state.status_code for sample in samples]
                    if any(code != 0 for code in codes):
                        raise RuntimeError(f"J1～J6 状态码 {codes}")
                    sequences = [sample.feedback_sequence for sample in samples]
                return
            except Exception as exc:
                last_issue = "；".join([*failed, str(exc)])
        raise RuntimeError(f"三次尝试后仍无法确认六轴全部失能：{last_issue}")

    def _read_samples(self, motors, sequences, attempts):
        for _ in range(attempts):
            for motor in motors:
                motor.request_feedback()
            sleep(.01)
            for bus in self._arm._ctrl_map.values():
                bus.poll_feedback_once()
            samples = [motor.get_state_snapshot() for motor in motors]
            if all(sample is not None and 0 <= sample.feedback_age_s <= _MAX_FEEDBACK_AGE
                   and (sequences is None or sample.feedback_sequence != sequences[i])
                   for i, sample in enumerate(samples)):
                return samples
        raise RuntimeError("未收到所有电机的新鲜反馈")

    def _guide(self, enabled):
        arm = self._arm
        motors = [arm._motor_map[name] for name in arm.arm.joint_names]
        sequences = None

        def read(status):
            nonlocal sequences
            samples = self._read_samples(motors, sequences, attempts=10 if status == 0 else 3)
            sequences = [sample.feedback_sequence for sample in samples]
            states = [sample.state for sample in samples]
            if any(s.status_code != status or s.fault_code
                   or not (0 < s.t_mos < 50 and 0 < s.t_rotor < 50) for s in states):
                raise RuntimeError("六轴驱动状态或温度异常")
            q, torque = np.array([(s.pos, s.torq) for s in states]).T
            model_q = -q
            if not np.isfinite([q, torque]).all():
                raise RuntimeError("关节位置或力矩反馈无效")
            outside = np.flatnonzero((model_q < self._model.lowerPositionLimit)
                                     | (model_q > self._model.upperPositionLimit))
            if outside.size:
                axis = outside[0]
                raise RuntimeError(
                    f"J{axis + 1} 超出模型关节限位，角度 {np.rad2deg(model_q[axis]):.3f}°"
                )
            if np.any(abs(torque) > self._model.effortLimit):
                raise RuntimeError(f"关节反馈力矩超限 {torque.round(3)} N·m")
            return q, states

        startup_positions = np.array([read(0)[0] for _ in range(5)])
        if np.max(np.ptp(startup_positions, axis=0)) > .001:
            raise RuntimeError("启动时关节位置变化超过 0.001 rad，未使能")
        target = startup_positions[-1]
        gravity = self._gravity(target)
        if np.any(abs(gravity) > self._model.effortLimit):
            raise RuntimeError(f"起点所需重力矩超过可用前馈 {gravity.round(3)} N·m，未使能")
        if self._stop_requested:
            return
        if not arm.arm.mode_mit():
            raise RuntimeError("六轴 MIT 模式切换失败")
        q, _ = read(0)
        if np.max(abs(q - target)) > .001:
            raise RuntimeError("切换模式时起点变化")
        target = q
        kp = arm.arm._mit_kp.copy()
        kd = arm.arm._mit_kd.copy()
        if not np.isfinite([kp, kd]).all() or np.any(kp <= 0) or np.any(kd <= 0):
            raise RuntimeError("MIT 增益无效")
        for motor, pos, p, d in zip(motors, target, kp, kd, strict=True):
            if self._stop_requested:
                return
            enabled.append(motor)
            motor.enable()
            motor.send_mit(float(pos), 0., float(p), float(d), 0.)

        start_time = last = monotonic()
        ff = np.zeros(6)
        while not self._stop_requested:
            q, states = read(1)
            now = monotonic()
            dt = now - last
            if not 0 < dt <= _MAX_FEEDBACK_AGE:
                raise RuntimeError("拖动控制周期超时")
            last = now
            elapsed = now - start_time
            alpha = np.clip(elapsed - 1.5, 0., 1.)
            error = q - target
            pos_axis = int(np.argmax(abs(error)))
            if alpha < 1 and abs(error[pos_axis]) > .02:
                raise RuntimeError(
                    f"J{pos_axis + 1} 启动位置偏差超过 0.02 rad，"
                    f"启动后 {elapsed:.3f} s，角度偏差 {np.rad2deg(error).round(3)}°，"
                    f"前馈 {ff.round(3)} N·m"
                )
            gravity = self._gravity(q)
            wanted = np.clip(gravity, -self._model.effortLimit, self._model.effortLimit)
            ff += np.clip(wanted - ff, -6. * dt, 6. * dt)
            command_q = q - (1. - alpha) * error
            command_kp = (1. - alpha) * kp + alpha * 1.5
            command_kd = (1. - alpha) * kd + alpha
            if self._stop_requested:
                break
            for motor, pos, p, d, tau in zip(motors, command_q, command_kp, command_kd, ff, strict=True):
                motor.send_mit(float(pos), 0., float(p), float(d), float(tau))
            if self._on_sample is not None:
                self._on_sample(elapsed, alpha, -q, -np.array([s.vel for s in states]),
                                -np.array([s.torq for s in states]), -gravity, -ff)
            if alpha == 1 and not self._started:
                self._started = True
                self._ready.set()

    def _gravity(self, motor_q):
        tau = -compute_generalized_gravity(self._model, -motor_q, self._data)
        if not np.isfinite(tau).all():
            raise RuntimeError("模型重力矩计算结果无效")
        return tau
