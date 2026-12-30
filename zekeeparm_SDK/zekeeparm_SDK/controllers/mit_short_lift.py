"""Supervised, unloaded ZK-XM115 MIT lift near the calibrated support pose."""

import csv
import time
from pathlib import Path

import numpy as np
import yaml

from ..actuator import RebotArm
from ..dynamics import compute_generalized_gravity, load_dynamics_model
from ..kinematics import compute_fk

NAMES = [f"joint{i}" for i in range(1, 7)] + ["gripper"]
TRACKING_LIMIT = 0.035
WRIST_PAUSE = 0.003
WRIST_STOP = 0.010
ref = np.array(
    [-0.002098, -0.013161, -0.030327, 0.032998, 0.010490, -0.000191, 0.018501]
)

# Model-axis Nm. The six motor axes have opposite signs, verified before connection.
maximum = np.array([0.0, 1.69, 7.73, 1.6, 0.0, 0.0])
ff = np.zeros(6)
ff[1:4] = [1.6832517376382843, 7.73, 1.58]
# Remove the measured direction-dependent component on the way down.
back = ff.copy()
back[1:3] = [1.33146, 7.15]


def smooth(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3 - 2 * x)


initial = np.array([0.0, 1.0, 0.55, 0.04, 0.0, 0.0])


def profile(t):
    if t < 1:
        return "load", 0.0, initial * smooth(t)
    if t < 4:
        s = smooth((t - 1) / 3)
        return "up", s, initial + (ff - initial) * s
    if t < 5.5:
        return "hold", 1.0, ff.copy()
    if t < 6:
        return "transfer", 1.0, ff + (back - ff) * smooth((t - 5.5) / 0.5)
    if t < 9:
        s = 1 - smooth((t - 6) / 3)
        return "down", s, initial + (back - initial) * s
    return "unload", 0.0, initial * (1 - smooth(t - 9))


def shoulder(request, previous, elbow, p0, delta, dt):
    # Limit J2 advance to the observed J3 progress during support transfer.
    fraction = np.clip((elbow - p0[2]) / delta[2], 0.0, 1.0)
    bound = p0[1] + delta[1] * fraction - 0.0015
    goal = max(request, bound)
    return previous + np.clip(goal - previous, -0.01 * dt, 0.01 * dt)


def wrist_trim(trim, error, dt):
    return np.clip(trim + np.clip(125 * error, -0.4, 0.4) * min(dt, 0.01), -0.6, 0.6)


def _configuration(source):
    path = source / "zekeep_bringup/config/zekeep_hardware.yaml"
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))["models"]["sixaxis"][
        "overrides"
    ]
    limits = []
    for name in NAMES:
        c = cfg["joint_calibration"][name]
        direction = 1 if name == "gripper" else -1
        if (c["direction"], c["gear_ratio"], c["encoder_zero"], c["ros_zero"]) != (
            direction,
            1,
            0,
            0,
        ):
            raise ValueError(f"Unexpected calibration for {name}")
        limits.append(
            sorted([direction * c["hard_lower"], direction * c["hard_upper"]])
        )
    if not np.isfinite(limits).all() or any(
        cfg["joint_calibration"][name]["hard_lower"]
        >= cfg["joint_calibration"][name]["hard_upper"]
        for name in NAMES
    ):
        raise ValueError("Invalid joint limits")
    model = load_dynamics_model()
    q = np.array(
        [0.00209808, 0.06580448, 0.07648563, -0.02574921, -0.00743866, 0.0005722]
    )
    expected = [0.0, 1.15527658, 7.224184, 1.81847917, -0.00007497, 0.00039032]
    if list(model.names[1:]) != NAMES[:6] or not np.allclose(
        compute_generalized_gravity(model, q), expected, atol=1e-6
    ):
        raise ValueError("Gravity calibration does not match the SDK model")
    return cfg, np.array(limits), model


def read_disabled_positions(arm):
    deadline = time.monotonic() + 3.0
    samples = []
    while time.monotonic() < deadline:
        states = arm.read_joint_states()
        if all(states.get(name) is not None for name in NAMES):
            if any(
                states[name].status_code != 0 or getattr(states[name], "fault_code", 0)
                for name in NAMES
            ):
                raise RuntimeError("七个电机必须处于正常失能状态")
            positions = np.array([states[name].pos for name in NAMES])
            if np.isfinite(positions).all():
                samples.append(positions)
                if len(samples) == 5:
                    if np.max(np.ptp(samples, axis=0)) <= 0.001:
                        return np.median(samples, axis=0)
                    samples.clear()
            else:
                samples.clear()
        else:
            samples.clear()
        time.sleep(0.05)
    raise RuntimeError("反馈不完整或当前位置不稳定")


def validate_path(points, current, limits, source, config):
    import pinocchio as pin

    if (
        not np.isfinite(points).all()
        or np.any(points < limits[:6, 0])
        or np.any(points > limits[:6, 1])
    ):
        raise RuntimeError("路径超出电机轴限位")

    urdf = source / "zekeep_bringup/description/urdf/sixaxis.urdf"
    srdf = source / "zekeep_moveit_config/config/zekeep.srdf"
    model = pin.buildModelFromUrdf(str(urdf))
    if list(model.names[1:]) != NAMES[:6] + ["gripper_joint", "right_joint"]:
        raise RuntimeError("碰撞模型的关节顺序异常")
    geometry = pin.buildGeomFromUrdf(
        model, str(urdf), pin.GeometryType.COLLISION, package_dirs=[str(source)]
    )
    geometry.addAllCollisionPairs()
    pin.removeCollisionPairs(model, geometry, str(srdf))
    if not geometry.collisionPairs:
        raise RuntimeError("碰撞模型缺少自碰撞对")
    data = model.createData()
    collision_data = geometry.createData()

    gripper = config["gripper"]
    closed = gripper["position_limits"]["close"]
    opened = gripper["position_limits"]["open"]
    if not 0 <= closed < opened <= 1.30 or not 0 < gripper["max_width_m"] <= 0.062:
        raise ValueError("Invalid gripper geometry")
    fraction = np.clip((current[6] - closed) / (opened - closed), 0.0, 1.0)
    finger = fraction * gripper["max_width_m"] / 2
    for index, motor in enumerate(points):
        q = np.r_[-motor, finger, finger]
        if np.any(q < model.lowerPositionLimit - 1e-12) or np.any(
            q > model.upperPositionLimit + 1e-12
        ):
            raise RuntimeError(f"路径第 {index + 1} 点超出模型关节限位")
        if pin.computeCollisions(model, data, geometry, collision_data, q, True):
            pair = geometry.collisionPairs[collision_data.collisionPairIndex]
            links = [
                model.frames[geometry.geometryObjects[i].parentFrame].name
                for i in (pair.first, pair.second)
            ]
            raise RuntimeError(f"路径第 {index + 1} 点自碰撞：{' / '.join(links)}")


def plan(pos, source, cfg, limits, model):
    if (
        not np.isfinite(pos).all()
        or max(abs(pos - ref)) > 0.001
        or np.any(pos < limits[:, 0])
        or np.any(pos > limits[:, 1])
    ):
        raise ValueError("起点变化或超限")
    goal = pos[:6].copy()
    goal[1:4] = [-0.019, -0.0373, 0.02575]
    path = np.linspace(pos[:6], goal, 121)
    validate_path(path, pos, limits, source, cfg)
    xyz = np.array([compute_fk(model, -p)[2][:3, 3] for p in path])
    d = (xyz - xyz[0]) * 1000
    if (
        np.max(abs(d[:, :2])) > 2
        or np.min(np.diff(d[:, 2])) < 0
        or not 3.6 < d[-1, 2] < 4.6
        or max(abs(goal - pos[:6])) * 1.5 / 3 > 0.01
    ):
        raise ValueError("path outside trial envelope")

    if not np.isfinite(d).all():
        raise ValueError("Invalid TCP path")
    return goal - pos[:6]


def check(p, v, tau, temps, target, limits):
    if (
        not np.isfinite(np.r_[p, v, tau, temps]).all()
        or min(temps) <= 0
        or max(temps) >= 45
    ):
        raise RuntimeError("telemetry or temperature")
    if np.any(p < limits[:, 0]) or np.any(p > limits[:, 1]) or max(abs(v)) > 0.25:
        raise RuntimeError("position or velocity")
    err = abs(p - target)
    if err[3] > WRIST_STOP or max(err) > TRACKING_LIMIT:
        raise RuntimeError(f"tracking {err}")
    if np.any(abs(tau) >= np.array([4, 6, 9, 4, 3, 3, 2])):
        raise RuntimeError(f"torque {tau}")
    return err[3] < WRIST_PAUSE and max(err) < 0.015


def run_mit_short_lift(
    arm: RebotArm, *, workspace: str | Path, trace_path: str | Path
) -> None:
    """Connect a dedicated idle arm, run one supervised lift, then disable and disconnect.

    Requires the matching workspace collision assets, a supported start, an empty
    gripper, independent fall protection and a present operator with power cutoff.
    Mode stays MIT. A fault may disable in place without returning to the support.
    The CSV is opened exclusively before connecting and written after shutdown.
    """
    if (
        arm.connected
        or arm.control_loop_active
        or getattr(arm, "_rebot_joint_mapping_installed", False)
    ):
        raise RuntimeError("Use a disconnected, unmapped RebotArm")
    if (
        arm.joint_names != NAMES
        or arm.arm.joint_names != NAMES[:6]
        or arm.gripper.joint_names != NAMES[6:]
    ):
        raise ValueError("Joint order mismatch")
    for i, j in enumerate(arm._all_joints, 1):
        if (j.vendor, j.model, j.motor_id, j.feedback_id) != (
            "damiao",
            "4340P" if i <= 3 else "4310",
            i,
            16 + i,
        ):
            raise ValueError(f"Motor configuration mismatch: {j.name}")
    source = Path(workspace) / "src"
    cfg, limits, model = _configuration(source)
    rows = []
    with Path(trace_path).open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "t",
                "stage",
                "phase",
                *[
                    k + "_" + n
                    for k in ["target", "ff", "motor", "vel", "torque", "mos", "rotor"]
                    for n in NAMES
                ],
            ]
        )
        stream.flush()
        arm.connect()
        # Do not broadcast disable to a robot already owned by another controller.
        try:
            plan(read_disabled_positions(arm), source, cfg, limits, model)
        except BaseException as error:
            errors = arm._close_handles()
            arm._connected = False
            if errors:
                raise RuntimeError(f"Preflight cleanup failed: {errors}") from error
            raise
        try:
            _run(arm, rows, source, cfg, limits, model)
        finally:
            try:
                arm.disconnect()
            finally:
                writer.writerows(rows)


def _run(a, rows, source, cfg, limits, model):
    if a.joint_names != NAMES or len(a._ctrl_map) != 1 or a.control_loop_active:
        raise RuntimeError("bus configuration")
    if not a.arm.mode_mit() or not a.gripper.mode_mit():
        raise RuntimeError("mode switch")
    motors = [a._motor_map[n] for n in NAMES]
    for m, lim in zip(motors, [28] * 3 + [10] * 4):
        if m.get_register_u32(10) != 1 or m.get_register_f32(23) != lim:
            raise RuntimeError("mode or torque mapping")
    p0 = read_disabled_positions(a)
    delta = plan(p0, source, cfg, limits, model)
    kp = np.r_[a.arm._mit_kp, a.gripper._mit_kp]
    kd = np.r_[a.arm._mit_kd, a.gripper._mit_kd]
    if not np.array_equal(kp, [160, 200, 200, 54, 54, 54, 8]) or not np.array_equal(
        kd, [5, 5, 5, 2, 2, 2, 1]
    ):
        raise RuntimeError("gain mismatch")
    if max(abs(read_disabled_positions(a) - p0)) > 0.001:
        raise RuntimeError("start moved")
    states = a.read_joint_states()
    for i, name in enumerate(NAMES):
        s = states.get(name)
        if (
            s is None
            or getattr(s, "fault_code", 0)
            or s.status_code
            or not np.isfinite([s.pos, s.vel, s.torq]).all()
            or abs(s.pos - p0[i]) > 0.001
            or not 0 < s.t_mos < 35
            or not 0 < s.t_rotor < 35
            or abs(s.vel) > 0.03
        ):
            raise RuntimeError("startup feedback")
    phase = paused = trim = 0.0
    target = p0.copy()
    p = p0.copy()
    bus = next(iter(a._ctrl_map.values()))
    bus.enable_all()
    start = last = time.monotonic()
    while True:
        now = time.monotonic()
        dt = now - last
        last = now
        if dt > 0.05 or now - start > 14:
            raise RuntimeError("loop timeout")
        stage, s, feed = profile(phase)
        previous = target[1]
        target[:6] = p0[:6] + delta * s
        if stage in ("up", "hold", "transfer", "down"):
            target[1] = shoulder(target[1], previous, p[2], p0, delta, min(dt, 0.01))
        if stage == "unload" and abs(target[1] - previous) > 0.001:
            raise RuntimeError("shoulder return incomplete")
        fade = smooth(phase) * smooth(10 - phase)
        feed[3] = np.clip(feed[3] + trim * fade, 0.0, maximum[3])
        tau = np.r_[-feed, 0.0]
        if not np.isfinite(tau).all() or np.any(abs(tau[:6]) > maximum):
            raise RuntimeError("feedforward")
        for i, m in enumerate(motors):
            m.send_mit(float(target[i]), 0.0, float(kp[i]), float(kd[i]), float(tau[i]))
        states = a.read_joint_states()
        st = [states[n] for n in NAMES]
        if any(
            x is None or x.status_code != 1 or getattr(x, "fault_code", 0) for x in st
        ):
            if now - start < 0.05 and all(
                x is not None
                and x.status_code in [0, 1]
                and not getattr(x, "fault_code", 0)
                for x in st
            ):
                time.sleep(0.003)
                continue
            raise RuntimeError(f"motor status {st}")
        p, v, actual, mos, rotor = np.array(
            [(x.pos, x.vel, x.torq, x.t_mos, x.t_rotor) for x in st]
        ).T
        rows.append(
            [now - start, stage, phase, *target, *tau, *p, *v, *actual, *mos, *rotor]
        )
        advance = check(p, v, actual, np.r_[mos, rotor], target, limits)
        if stage in ("up", "down", "hold", "transfer"):
            trim = wrist_trim(trim, p[3] - target[3], dt)
        if p[2] < -0.0395:
            raise RuntimeError("J3 excursion")
        if phase >= 10:
            if max(abs(p - p0)) > 0.01:
                raise RuntimeError("Return feedback outside tolerance")
            break
        if stage in ("up", "down") and not advance:
            paused += dt
            if paused > 1:
                raise RuntimeError("tracking pause timeout")
        else:
            phase = min(10.0, phase + min(dt, 0.01))
            paused = 0.0
        time.sleep(max(0.0, 0.005 - (time.monotonic() - now)))
