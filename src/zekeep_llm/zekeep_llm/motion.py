"""Preflight every endpoint before sending a joint motion."""
import math
from .planner import validate_arguments

JOINT_NAMES=[f'joint{i}' for i in range(1,7)]
LIMITS=[(-2.58,2.58),(0,3.7),(0.00,3.7),(-1.57,1.57),(-1.57,1.57),(-1.57,1.57)]
MAX_SPEED=.30


def rpy_quaternion(rpy):
    roll, pitch, yaw = [angle / 2 for angle in rpy]
    cr, cp, cy = math.cos(roll), math.cos(pitch), math.cos(yaw)
    sr, sp, sy = math.sin(roll), math.sin(pitch), math.sin(yaw)
    return [sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy]


def quaternion_product(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx,
            aw*bz + ax*by - ay*bx + az*bw,
            aw*bw - ax*bx - ay*by - az*bz]


def quaternion_rpy(quaternion):
    x, y, z, w = quaternion
    return [math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            math.asin(max(-1.0, min(1.0, 2*(w*y-z*x)))),
            math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))]


def checked_joints(values):
    if len(values)!=6 or any(type(v) not in (float,int) or not math.isfinite(v) or not low<=v<=high for v,(low,high) in zip(values,LIMITS)):
        raise ValueError('六关节反馈/目标不是有效限位内 rad 数值')
    return list(map(float,values))


def joint_segments(current,arguments):
    validate_arguments('move_joints',arguments)
    current=checked_joints(current)
    delta=arguments['positions_rad']
    target=[x+y for x,y in zip(current,delta)] if arguments.get('relative') else delta
    targets=[]
    for _ in range(arguments.get('repeat',1)):
        if arguments.get('oscillate'):targets.append([x-y for x,y in zip(current,delta)])
        targets.append(target)
        if arguments.get('relative') and not arguments.get('oscillate'):targets.append(current)
    if arguments.get('oscillate'):targets.append(current)
    segments=[];previous=current
    for point in targets:
        point=checked_joints(point)
        duration=max(arguments.get('duration_s',2),max(abs(x-y) for x,y in zip(previous,point))*1.5/MAX_SPEED)
        segments.append((point,duration));previous=point
    if sum(t for _,t in segments)>1800:raise ValueError('按低速限制计算后超过 1800 秒')
    return segments


def cartesian_joint_segments(current, waypoints, duration):
    """Retain every Cartesian planning waypoint and respect the cubic speed bound."""
    previous = checked_joints(current)
    targets = []
    for waypoint in waypoints:
        target = checked_joints(waypoint)
        distance = max(abs(a-b) for a,b in zip(previous, target))
        if distance > .25:
            raise RuntimeError('笛卡尔轨迹存在关节跳变')
        if distance > 1e-9:
            targets.append((target, distance))
        previous = target
    if not targets:
        raise RuntimeError('笛卡尔轨迹没有有效运动点')
    segment_time = max(.02, duration / len(targets))
    return [(target, max(segment_time, 1.5 * distance / MAX_SPEED)) for target, distance in targets]
