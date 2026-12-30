#!/usr/bin/env python3
"""Offline consistency check for the two sixaxis.urdf copies.

bringup copy carries visual/collision meshes and prismatic gripper
joints; grasp copy is the slim SDK-kinematics model with fixed gripper
joints. They must agree on the shared physics: six arm joints
(origin/axis/limit), link mass/inertia, and TCP. Visual/collision,
robot name, and gripper joint type are ignored on purpose.

Exit 0 = consistent, 1 = drift found.
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
BRINGUP = ROOT / "src/zekeep_bringup/description/urdf/sixaxis.urdf"
GRASP = ROOT / "src/zekeep_grasp/config/sixaxis.urdf"
ARM_JOINTS = [f"joint{i}" for i in range(1, 7)]
TCP_LINKS = ["grasp_tcp", "official_tcp"]
TOL = 1e-9


def vec(text):
    return [float(x) for x in (text or "0 0 0").split()]


def close(a, b):
    return len(a) == len(b) and all(abs(x - y) <= TOL for x, y in zip(a, b))


def parse(path):
    root = ET.parse(path).getroot()
    joints = {}
    for j in root.findall("joint"):
        origin = j.find("origin")
        axis = j.find("axis")
        limit = j.find("limit")
        joints[j.get("name")] = {
            "parent": j.find("parent").get("link"),
            "child": j.find("child").get("link"),
            "origin_xyz": vec(origin.get("xyz")) if origin is not None else [0, 0, 0],
            "origin_rpy": vec(origin.get("rpy")) if origin is not None else [0, 0, 0],
            "axis": vec(axis.get("xyz")) if axis is not None else [1, 0, 0],
            "limit": None if limit is None else {
                k: float(limit.get(k)) for k in ("lower", "upper", "effort", "velocity")
                if limit.get(k) is not None
            },
        }
    links = {}
    for lnk in root.findall("link"):
        inertial = lnk.find("inertial")
        if inertial is None:
            links[lnk.get("name")] = None
            continue
        mass = inertial.find("mass")
        inertia = inertial.find("inertia")
        origin = inertial.find("origin")
        links[lnk.get("name")] = {
            "mass": float(mass.get("value")) if mass is not None else 0.0,
            "inertia": {k: float(inertia.get(k)) for k in
                        ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")} if inertia is not None else {},
            "origin_xyz": vec(origin.get("xyz")) if origin is not None else [0, 0, 0],
            "origin_rpy": vec(origin.get("rpy")) if origin is not None else [0, 0, 0],
        }
    return joints, links


def main():
    errors = []
    bj, bl = parse(BRINGUP)
    gj, gl = parse(GRASP)

    for name in ARM_JOINTS:
        if name not in bj or name not in gj:
            errors.append(f"{name}: missing in one copy")
            continue
        a, b = bj[name], gj[name]
        for key in ("parent", "child"):
            if a[key] != b[key]:
                errors.append(f"{name}.{key}: {a[key]} != {b[key]}")
        for key in ("origin_xyz", "origin_rpy", "axis"):
            if not close(a[key], b[key]):
                errors.append(f"{name}.{key}: {a[key]} != {b[key]}")
        if (a["limit"] is None) != (b["limit"] is None):
            errors.append(f"{name}.limit: present in one copy only")
        elif a["limit"] is not None:
            for k in set(a["limit"]) | set(b["limit"]):
                if abs(a["limit"].get(k, 0) - b["limit"].get(k, 0)) > TOL:
                    errors.append(f"{name}.limit.{k}: {a['limit'].get(k)} != {b['limit'].get(k)}")

    # TCP joints: fixed transforms to grasp_tcp / official_tcp
    for joints, label in ((bj, "bringup"), (gj, "grasp")):
        pass
    tcp_a = {j["child"]: j for j in bj.values() if j["child"] in TCP_LINKS}
    tcp_b = {j["child"]: j for j in gj.values() if j["child"] in TCP_LINKS}
    for name in TCP_LINKS:
        if name not in tcp_a or name not in tcp_b:
            errors.append(f"TCP {name}: missing in one copy")
            continue
        for key in ("parent",):
            if tcp_a[name][key] != tcp_b[name][key]:
                errors.append(f"TCP {name}.{key}: {tcp_a[name][key]} != {tcp_b[name][key]}")
        for key in ("origin_xyz", "origin_rpy"):
            if not close(tcp_a[name][key], tcp_b[name][key]):
                errors.append(f"TCP {name}.{key}: {tcp_a[name][key]} != {tcp_b[name][key]}")

    # Link mass/inertia for links present in both copies
    for name in sorted(set(bl) & set(gl)):
        a, b = bl[name], gl[name]
        if (a is None) != (b is None):
            errors.append(f"link {name}: inertial present in one copy only")
            continue
        if a is None:
            continue
        if abs(a["mass"] - b["mass"]) > TOL:
            errors.append(f"link {name}.mass: {a['mass']} != {b['mass']}")
        for k in set(a["inertia"]) | set(b["inertia"]):
            if abs(a["inertia"].get(k, 0) - b["inertia"].get(k, 0)) > TOL:
                errors.append(f"link {name}.inertia.{k}: {a['inertia'].get(k)} != {b['inertia'].get(k)}")
        for key in ("origin_xyz", "origin_rpy"):
            if not close(a[key], b[key]):
                errors.append(f"link {name}.inertial.{key}: {a[key]} != {b[key]}")

    if errors:
        print("URDF consistency FAILED:")
        for e in errors:
            print(" -", e)
        return 1
    print("URDF consistency OK: six joints, link mass/inertia, TCP agree")
    return 0


if __name__ == "__main__":
    sys.exit(main())
