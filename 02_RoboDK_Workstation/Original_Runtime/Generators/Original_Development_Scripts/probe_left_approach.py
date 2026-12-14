"""Measure PiPER home clearance and Support Base reach in the new layout."""
import json
import math
from pathlib import Path
import sys

from trial_layout import PROJECT, apply_trial
from collision_validator import apply_map, bounds, contacts, physical_items
from repair_common import Mat, connect, eye, invH, item, read, rotx, rotz, transl
from workspace_constraints import WorkspaceConstraints
import numpy as np

sys.path.insert(0, str(PROJECT / "models" / "Reference_Runtime"))
from kinematics import solve_ik


def evaluate_ik(robot, world, seed_angle):
    flange = invH(robot.PoseAbs()) * world * invH(robot.PoseTool())
    seeds = [[seed_angle, 162, -123, 0, 55, a] for a in (-80, 10, 80)]
    lower, upper, _ = robot.JointLimits()
    for seed in seeds:
        q = solve_ik(flange.rows, seed)
        if q is None:
            continue
        if np.any(q < lower.list()) or np.any(q > upper.list()):
            continue
        err = float(np.max(abs(np.asarray(robot.SolveFK(q.tolist()).rows) - flange.rows)))
        if err < 0.002:
            return q.tolist()
    return None


def main():
    r = connect()
    r.Render(False)
    robot = item(r, "RA1_PiPER")
    belt = item(r, "Conveyor_B_Infeed")
    support = item(r, "Support Base")
    home = robot.Joints().list()
    config = read("Infeed_Allocation.json")
    spec = next(row for row in config if row["name"] == "Support Base")
    pick_feed = spec["pick_axis_mm"]
    poses = {x["name"]: x for x in read("Final_CAD_Poses.json")}
    fixture_support = np.asarray(poses[support.Name()]["bbox"]["min"]) + np.asarray(poses[support.Name()]["bbox"]["size"]) / 2
    output = []
    try:
        for x, y, angle in [(1690, 350, -15), (1670, 355, -15), (1650, 355, 0), (1650, 355, -10), (1630, 335, 0)]:
            apply_trial(r, [-150, 150, 80, 150, x, y, angle, 2550, 250, 90])
            apply_map(r)
            at_home = contacts(r)
            safe, info = WorkspaceConstraints(r).safe_waiting()
            outside = bounds(r, physical_items(r))
            result = {"base_xy_yaw": [x, y, angle], "home_collisions": at_home, "home_bounds": outside,
                      "piper_home_outside_shared_zones": safe["RA1"], "endpoints": []}
            output.append(result)
            if at_home or outside or not safe["RA1"]:
                print("IDLE_GATE", result, flush=True)
                continue
            try:
                belt.setJoints([pick_feed])
                r.Update()
                box = support.setParam("BoundingBox")
                pick = np.asarray(box["min"]) + np.asarray(box["size"]) / 2
                for yaw in (-90, 0, 90, 180):
                    work = [("pick", pick, yaw), ("place", fixture_support, yaw + 180)]
                    audit = {"pickup_yaw": yaw}
                    record = []
                    for label, pos, orient in work:
                        azimuth = math.degrees(math.atan2(pos[1] - y, pos[0] - x)) - angle
                        for suffix, reach in (("_approach", 55), ("", 0)):
                            target = transl(*(pos + [0, 0, reach])) * rotz(math.radians(orient)) * rotx(math.pi)
                            q = evaluate_ik(robot, target, azimuth)
                            collisions = None
                            if q is not None:
                                robot.setJoints(q)
                                collisions = contacts(r)
                            record.append({"label": label + suffix, "world_tcp_mm": target.Pos(), "joints": q, "collisions": collisions})
                    audit["points"] = record
                    result["endpoints"].append(audit)
                print((x, y, angle), "home OK", [(a["pickup_yaw"], [(p["label"], p["joints"] is not None, p["collisions"]) for p in a["points"]]) for a in result["endpoints"]], flush=True)
            finally:
                robot.setJoints(home)
                belt.setJoints([0])
        path = Path(__file__).with_name("piper_reach_screen.json")
        path.write_text(json.dumps(output, ensure_ascii=False, indent=2), encoding="utf-8")
    finally:
        robot.setJoints(home)
        belt.setJoints([0])
        apply_trial(r, [-150, 150, 80, 150, 1690, 320, -15, 2550, 250, 90])
        apply_map(r)
        r.Render(True)
        r.Disconnect()


if __name__ == "__main__":
    main()
