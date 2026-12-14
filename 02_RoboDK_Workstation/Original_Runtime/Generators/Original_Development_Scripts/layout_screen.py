"""Screen offline layout offsets using the deployed RoboDK models."""
import itertools
import json
import math
import pathlib
import sys

PROJECT = pathlib.Path(sys.argv[1]).resolve()
sys.path.insert(0, str(PROJECT / "scripts"))

import numpy as np
from repair_common import Mat, connect, eye, invH, item, read, rotx, rotz, transl


def limit_vectors(robot):
    lower, upper, _ = robot.JointLimits()
    return np.array(lower.list()), np.array(upper.list())


def solve(robot, base_inverse, tool, target, limits, seed, required_branch=None):
    raw = np.asarray(robot.SolveIK_All(base_inverse * target, tool, eye(4)).rows)
    if not raw.size:
        return None
    lower, upper = limits
    choices = [q[:6] for q in raw.T if len(q) >= 6 and np.all(q[:6] >= lower) and np.all(q[:6] <= upper)]
    if required_branch is not None:
        elbow, wrist = required_branch
        choices = [q for q in choices if q[2] * elbow > 0 and q[4] * wrist > 0]
    return min(choices, key=lambda q: np.linalg.norm(q - seed), default=None)


def point_time(distance, maximum, acceleration):
    ramp_distance = maximum**2 / acceleration
    if distance <= ramp_distance:
        return 2 * math.sqrt(distance / acceleration)
    return distance / maximum + maximum / acceleration


def joint_time(a, b):
    return point_time(float(max(abs(np.asarray(a) - np.asarray(b)))), 30, 60)


def screen_fr5(robot, params, base_in, product_in):
    source_base, tool, limits, home = params
    passing = []
    for belt_x, belt_y in itertools.product((-200, -150, -100, -50, 0), (100, 150, 200, 250)):
        offset = transl(belt_x, belt_y, 0)
        pick = offset * base_in["Pick_Approach"]
        low_pick = offset * base_in["Pick_Align"]
        for x, y, yaw in itertools.product((2280, 2310, 2350, 2400, 2450, 2500, 2550), (200, 250, 300, 350, 400), (60, 75, 90, 105, 120)):
            pose = transl(x, y, source_base[2, 3]) * rotz(math.radians(yaw))
            inverse = invH(pose)
            pickup = solve(robot, inverse, tool, pick, limits, home)
            if pickup is None:
                continue
            branch = np.sign(pickup[[2, 4]])
            q_down = solve(robot, inverse, tool, low_pick, limits, pickup, branch)
            if q_down is None:
                continue

            # The FR5 base transfer flips the TCP yaw over the worktable.
            place = solve(robot, inverse, tool, base_in["Carry_Above_Worktable"], limits, pickup)
            if place is None or solve(robot, inverse, tool, base_in["Place_On_Fixture"], limits, place, np.sign(place[[2, 4]])) is None:
                continue
            finished_pick = solve(robot, inverse, tool, product_in["Finished_Lift"], limits, home, (1, -1))
            if finished_pick is None:
                continue
            finished_carry = solve(robot, inverse, tool, product_in["Finished_Carry_To_Output"], limits, finished_pick, (1, -1))
            if finished_carry is None:
                continue
            if solve(robot, inverse, tool, product_in["Finished_Pick_Align"], limits, finished_pick, (1, -1)) is None:
                continue
            if solve(robot, inverse, tool, product_in["Finished_Place_On_Output"], limits, finished_carry, (1, -1)) is None:
                continue
            base_j = joint_time(home, pickup) + joint_time(pickup, place) + joint_time(place, home)
            output_j = joint_time(home, finished_pick) + joint_time(finished_carry, home)
            passing.append({
                "belt_dx": belt_x, "belt_dy": belt_y, "x": x, "y": y, "yaw_deg": yaw,
                "estimated_base_j_seconds": base_j, "estimated_output_j_seconds": output_j,
                "estimated_joint_seconds": base_j + output_j,
                "base_pick_approach_joints": pickup.tolist(),
                "base_place_approach_joints": place.tolist(),
            })
    return sorted(passing, key=lambda row: row["estimated_joint_seconds"])


def screen_piper(link, robot, params):
    source_base, tool, limits, home = params
    alloc = next(row for row in read("Infeed_Allocation.json") if row["name"] == "Support Base")
    x0, y0, z0 = alloc["pick_center_world"]
    station_poses = (transl(2000, -91.5, 807.5), transl(2000, -91.5, 887.5))
    passing = []
    for dx, dy in itertools.product((0, 50, 100, 150, 200), (100, 150, 200, 250)):
        for x, y, yaw in itertools.product((1590, 1630, 1670, 1690), (280, 320, 360, 400), (-30, -15, 0, 15, 30)):
            pose = transl(x, y, source_base[2, 3]) * rotz(math.radians(yaw))
            inverse = invH(pose)
            pick_p = transl(x0 + dx, y0 + dy, z0 + 17.5)
            approach_p = transl(0, 0, 80) * pick_p
            for angle in (0, 90, 180, -90):
                orient = rotz(math.radians(angle)) * rotx(math.pi)
                q_in_app = solve(robot, inverse, tool, approach_p * orient, limits, home)
                if q_in_app is None:
                    continue
                q_in = solve(robot, inverse, tool, pick_p * orient, limits, q_in_app)
                if q_in is None:
                    continue
                # Component yaw in stock versus CAD is -90 degrees, so place with the corresponding tool yaw.
                place_orient = rotz(math.radians(angle + 90)) * rotx(math.pi)
                q_place_app = solve(robot, inverse, tool, station_poses[1] * place_orient, limits, q_in_app)
                if q_place_app is None or solve(robot, inverse, tool, station_poses[0] * place_orient, limits, q_place_app) is None:
                    continue
                passing.append({
                    "belt_dx": dx, "belt_dy": dy, "x": x, "y": y, "yaw_deg": yaw, "pick_yaw_deg": angle,
                    "estimated_support_joint_seconds": joint_time(home, q_in_app) + joint_time(q_in_app, q_place_app) + joint_time(q_place_app, home),
                    "support_approach_joints": q_in_app.tolist(),
                })
    return sorted(passing, key=lambda row: row["estimated_support_joint_seconds"])


def parameters(robot):
    return robot.PoseAbs(), robot.PoseTool(), limit_vectors(robot), np.asarray(robot.Joints().list())


def main():
    base = {row["label"]: Mat(row["tcp_world"]) for row in read("FR5_Base_Transfer_After_Repair.json")["waypoints"]}
    finished = {row["label"]: Mat(row["target_world"]) for row in read("Finished_Product_With_Screws_Transfer.json")["motions"] if "target_world" in row}
    result = {}
    r = connect()
    try:
        for name in ("RA2_FR5", "RA1_PiPER"):
            robot = item(r, name)
            if name == "RA2_FR5":
                result[name] = screen_fr5(robot, parameters(robot), base, finished)
            else:
                result[name] = screen_piper(r, robot, parameters(robot))
            print(name, "IK candidates", len(result[name]), "best", result[name][:6], flush=True)
            pathlib.Path(__file__).with_name("layout_screen.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    finally:
        r.Disconnect()


if __name__ == "__main__":
    main()
