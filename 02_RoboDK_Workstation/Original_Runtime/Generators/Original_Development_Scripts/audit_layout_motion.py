"""Audit layout boundary samples, then run the original offline checks."""
import json
import math
import pathlib
import runpy
import sys

PROJECT = pathlib.Path(sys.argv[1]).resolve()
sys.path.insert(0, str(PROJECT / "scripts"))

import numpy as np
from repair_common import CFG, ROOT, Mat, connect, eye, invH
from robodk.robolink import Item, ITEM_TYPE_ROBOT
from workspace_constraints import WorkspaceConstraints

LOWER = np.array([0.0, -1215.0, 0.0])
UPPER = np.array([12200.0, 1215.0, 2590.0])
JOINT_STEP = 2.0
LINEAR_STEP = 5.0
MOVE_J = Item.MoveJ
MOVE_L = Item.MoveL
measurements = []


def clearance(objects):
    distance = math.inf
    closest = None
    for obj in objects:
        box = obj.setParam("BoundingBox")
        if max(box["size"]) == 0:
            continue
        gaps = np.r_[np.asarray(box["min"]) - LOWER, UPPER - np.asarray(box["max"])]
        i = int(np.argmin(gaps))
        if gaps[i] < distance:
            distance, closest = float(gaps[i]), (obj.Name(), ("X min", "Y min", "Z min", "X max", "Y max", "Z max")[i])
    return distance, closest


def z_floor_contact_allowed(name, face, margin):
    return face == "Z min" and abs(margin) < 0.002 and name.startswith("Conveyor_")


def sample_pose(robot, joints, bodies):
    robot.setJoints(joints)
    robot.link.Update()
    gap, closest = clearance(bodies)
    if gap < -0.001 and not z_floor_contact_allowed(*closest, gap):
        raise RuntimeError(f"{robot.Name()} exceeded workspace at {closest}: {gap:.3f} mm")
    horizontal = math.inf
    for body in bodies:
        box = body.setParam("BoundingBox")
        if max(box["size"]) > 0:
            horizontal = min(horizontal, *list(np.asarray(box["min"][:2]) - LOWER[:2]), *list(UPPER[:2] - np.asarray(box["max"][:2])))
    return max(0.0, gap), horizontal, closest


def append_measurement(robot, mode, samples, target_fn, actual_move):
    start = robot.Joints().list()
    bodies = WorkspaceConstraints(robot.link).bodies(robot)
    # Fixture-attached components have separate static checks. A carried
    # object is a tool descendant and is included here.
    values = []
    length_mm = 0.0
    previous = None
    try:
        for q in samples:
            pos = np.array(target_fn(q))
            if previous is not None:
                length_mm += np.linalg.norm(pos - previous)
            previous = pos
            values.append(sample_pose(robot, q, bodies))
    finally:
        robot.setJoints(start)
        robot.link.Update()
    actual_move()
    last = robot.Joints().list()
    if max(abs(np.asarray(last) - samples[-1])) > 0.1:
        raise RuntimeError(f"{robot.Name()} used different joint endpoints than the checked samples.")
    minimum = min(values, key=lambda value: value[0])
    measurements.append({
        "robot": robot.Name(),
        "kind": mode,
        "sample_count": len(values),
        "min_3d_boundary_clearance_mm": minimum[0],
        "closest_3d_boundary": minimum[2],
        "min_xy_boundary_clearance_mm": min(value[1] for value in values),
        "max_joint_displacement_deg": float(max(abs(np.asarray(last) - start))),
        "tcp_path_mm": float(length_mm),
    })


def move_j(robot, target, blocking=True):
    if robot.Type() != ITEM_TYPE_ROBOT or not isinstance(target, (tuple, list, np.ndarray)):
        return MOVE_J(robot, target, blocking)
    start, end = np.array(robot.Joints().list()), np.array(target)
    delta = float(max(abs(end - start)))
    step = LINEAR_STEP if robot.Name().startswith("Conveyor_") else JOINT_STEP
    samples = [row.tolist() for row in np.linspace(start, end, max(2, math.ceil(delta / step) + 1))]
    tcp = robot.PoseTool()
    base = robot.PoseAbs()
    append_measurement(robot, "MoveJ", samples, lambda q: (base * robot.SolveFK(q) * tcp).Pos(),
                       lambda: MOVE_J(robot, target, blocking))


def move_l(robot, target, blocking=True):
    if robot.Type() != ITEM_TYPE_ROBOT or not isinstance(target, Mat):
        return MOVE_L(robot, target, blocking)
    reference = robot.PoseFrame()
    tcp = robot.PoseTool()
    q = robot.Joints().list()
    start = robot.SolveFK(q) * tcp
    end = reference * target
    if not np.allclose(np.asarray(start.rows)[:3, :3], np.asarray(end.rows)[:3, :3], atol=1e-4):
        raise RuntimeError("Linear audit requires the constant TCP orientation used by the replay.")
    p0, p1 = np.asarray(start.Pos()), np.asarray(end.Pos())
    n = math.ceil(np.linalg.norm(p1 - p0) / LINEAR_STEP)
    baseline = Mat([row[:] for row in end.rows])
    samples = [q]
    lower, upper, _ = robot.JointLimits()
    low, high = np.asarray(lower.list()), np.asarray(upper.list())
    for p in np.linspace(p0, p1, n + 1)[1:]:
        baseline.setPos(p.tolist())
        new_q = robot.SolveIK(baseline, q, tcp, eye(4)).list()
        if len(new_q) != 6 or np.any(np.asarray(new_q) < low - 0.001) or np.any(np.asarray(new_q) > high + 0.001):
            raise RuntimeError("RoboDK did not return an in-limit joint sample for the straight path.")
        if not np.allclose(np.asarray((robot.SolveFK(new_q) * tcp).rows), np.asarray(baseline.rows), atol=0.001):
            raise RuntimeError("The sampled joints do not reach the required linear path.")
        if max(abs(np.asarray(new_q) - q)) > 25.0:
            raise RuntimeError("The linear sample changed IK branch.")
        samples.append(new_q)
        q = new_q
    append_measurement(robot, "MoveL", samples, lambda point: (robot.SolveFK(point) * tcp).Pos(),
                       lambda: MOVE_L(robot, target, blocking))


def main():
    assert CFG["api_host"] == "127.0.0.1" and CFG["api_port"] == 20501
    assert "SB_IAR_Layout_Optimized" in ROOT.parts and ROOT == PROJECT
    script = sys.argv[2]
    assert script in {
        "validate_gripper_migration", "validate_right_infeed_segment", "validate_fr5_base_transfer",
        "validate_finished_with_screws_transfer",
    }
    log_dir = PROJECT.parents[1] / "Local_Validation"
    log_dir.mkdir(exist_ok=True)
    Item.MoveJ = move_j
    Item.MoveL = move_l
    try:
        runpy.run_path(str(PROJECT / "scripts" / (script + ".py")), run_name="__main__")
    finally:
        Item.MoveJ = MOVE_J
        Item.MoveL = MOVE_L
        report = {"joint_step_deg": JOINT_STEP, "linear_step_mm": LINEAR_STEP, "workspace_min_mm": list(LOWER),
                  "workspace_max_mm": list(UPPER), "motions": measurements}
        (log_dir / (script + "_workspace.json")).write_text(json.dumps(report, indent=2), encoding="utf-8")
        print("Workspace audit", len(measurements), "executed moves,", sum(m["sample_count"] for m in measurements),
              "samples", flush=True)


if __name__ == "__main__":
    main()
