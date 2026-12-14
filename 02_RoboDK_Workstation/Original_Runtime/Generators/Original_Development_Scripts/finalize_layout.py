"""Save the validated development layout and refresh its live configuration."""
import csv
import json
import math
from pathlib import Path
import sys

from trial_layout import PROJECT, apply_trial, get_baseline
from collision_validator import apply_map, bounds, contacts, physical_items
from repair_common import CFG, Mat, connect, item, read, station, transl
import numpy as np
from workspace_constraints import WorkspaceConstraints

ROBOT_NAMES = ("RA1_PiPER", "RA2_FR5", "RA3_PiPER")
LAYOUT_NAMES = ("Conveyor_A_Infeed_Layout", "Conveyor_B_Infeed_Layout", "Conveyor_Output_Layout")
PHYSICAL_NAMES = (*ROBOT_NAMES, "Conveyor_A_Infeed", "Conveyor_B_Infeed", "Conveyor_Output")


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def write(path, data):
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temp.replace(path)


def save_position_table(source, current):
    path = PROJECT / "Robot_Position_Before_After.csv"
    columns = ["Object", "Before_X_mm", "Before_Y_mm", "Before_Z_mm", "Before_Yaw_deg",
               "After_X_mm", "After_Y_mm", "After_Z_mm", "After_Yaw_deg", "Status", "Evidence"]
    with path.open("w", newline="", encoding="utf-8") as handle:
        out = csv.writer(handle)
        out.writerow(columns)
        for name in ROBOT_NAMES + LAYOUT_NAMES:
            before = source[name]
            after = current[name]
            out.writerow([name, *pose_info(before), *pose_info(after),
                          "LAYOUT_REPLAYED", "Local_Validation/Layout_Validation.json"])


def pose_info(matrix):
    return [round(matrix[i][3], 3) for i in range(3)] + [round(math.degrees(math.atan2(matrix[1][0], matrix[0][0])), 3)]


def summary(robots, bounds_by_name):
    rows = []
    for name in PHYSICAL_NAMES:
        box = bounds_by_name[name]
        gap = min(box["min"][0], box["min"][1] + 1215, 12200 - box["max"][0], 1215 - box["max"][1])
        rows.append({"name": name, "xyz_yaw_deg": pose_info(robots[name]), "bbox": box, "xy_boundary_clearance_mm": gap})
    return rows


def main():
    assert CFG["api_host"] == "127.0.0.1" and CFG["api_port"] == 20501
    deployment = PROJECT.parents[1]
    assert deployment.name == "SB_IAR_Layout_Optimized"
    log_dir = deployment / "Local_Validation"
    original = deployment.with_name("SB_IAR_Workstation") / "Project" / "integrated_repair"
    main_rdk = PROJECT / "Group14_3Robot_Repaired.rdk"
    r = connect()
    try:
        arms = {name: item(r, name) for name in ROBOT_NAMES}
        components = read("Infeed_Allocation.json")
        checked_parts = {row["name"]: item(r, row["name"]) for row in components}
        before = get_baseline(r)
        old_robots = load(original / "config" / "robots.yaml")
        baseline = {name: old_robots[name]["base_world"] for name in ROBOT_NAMES}
        baseline.update({name: before[name] for name in LAYOUT_NAMES[:2]})
        baseline[LAYOUT_NAMES[2]] = item(r, LAYOUT_NAMES[2]).PoseAbs().rows
        offsets = [float(x) for x in sys.argv[2:12]]
        apply_trial(r, offsets)
        count = apply_map(r)
        blocked = bounds(r, physical_items(r))
        collision_list = contacts(r)
        if count != 6105 or blocked or collision_list:
            raise RuntimeError(("Final layout failed static checks", count, blocked, collision_list))
        safe, proof = WorkspaceConstraints(r).safe_waiting()
        if not (safe["RA1"] and safe["RA2"]):
            raise RuntimeError(("New assembly-arm waiting poses overlap a shared zone", proof))
        current = {name: item(r, name).PoseAbs().rows for name in set(PHYSICAL_NAMES) | set(LAYOUT_NAMES)}
        checks = {}
        for script, evidence, status, expected_moves in (
            ("validate_gripper_migration", "Migration_Gripper_Replay.json", "GRIPPER_REPLAY_PASS", 4),
            ("validate_right_infeed_segment", "Right_Infeed_Path_Validation.json", "PASS_130MM_INFEED_TRANSPORT", 1),
            ("validate_fr5_base_transfer", "FR5_Base_Transfer_After_Repair.json", "GEOMETRIC_BASE_TRANSFER_PASS_CONDITIONAL", 8),
            ("validate_finished_with_screws_transfer", "Finished_Product_With_Screws_Transfer.json",
             "TRANSPORT_WITH_26_SCREWS_PASS_CONDITIONAL_INTERNAL_FIT_AND_PAYLOAD_UNVERIFIED", 7),
        ):
            result = read(evidence)
            sample_file = log_dir / (script + "_workspace.json")
            envelope = load(sample_file)["motions"]
            assert result["status"] == status and len(envelope) == expected_moves
            checks[script] = {"status": status, "sample_count": sum(m["sample_count"] for m in envelope),
                              "min_xy_boundary_clearance_mm": min(m["min_xy_boundary_clearance_mm"] for m in envelope)}
        for side in ("A", "B"):
            belt_trial = load(log_dir / f"Infeed_{side}_Staged_Travel.json")
            assert belt_trial["status"] == "PASS" and belt_trial["reset_contacts"] == []
            checks[f"infeed_{side}"] = belt_trial

        for name, arm in arms.items():
            old_robots[name]["base_world"] = arm.PoseAbs().rows
            old_robots[name]["home_status"] = "Checked in the deployed layout; see Local_Validation/Layout_Validation.json"
        for row in components:
            part = checked_parts[row["name"]]
            assert part.Parent().Name() == row["frame"]
            row["initial_world_pose"] = part.PoseAbs().rows
            row["bbox"] = part.setParam("BoundingBox")
            layout = item(r, row["conveyor"] + "_Layout")
            row["pick_center_world"] = (layout.PoseAbs() * transl(850, 150, 750)).Pos()
            row["supply_validated"] = True
            row["supply_validation"] = "Isolated staged conveyor travel; preceding parts removed from the belt as per sequence."
        zone_cfg = load(original / "config" / "safety_zones.yaml")
        # Supply guides follow the conveyor layouts. The shared zones used by
        # the scheduler and the tested wait joint postures stay as configured.
        for zone in zone_cfg["zones"]:
            if zone["name"] == "RA1_Supply_Zone":
                zone["center_mm"][0] += offsets[2]
                zone["center_mm"][1] += offsets[3]
            if zone["name"] == "RA2_Supply_Zone":
                zone["center_mm"][0] += offsets[0]
                zone["center_mm"][1] += offsets[1]
            guide = r.Item("SafetyZone_" + zone["name"])
            if guide.Valid() and guide.Name() == "SafetyZone_" + zone["name"] and zone["name"].endswith("_Supply_Zone"):
                pose = guide.PoseAbs()
                pose.setPos(zone["center_mm"])
                guide.setPoseAbs(pose)

        r.setViewPose(transl(0, 0, -5450) * transl(-2450, -260, -750))
        r.Render(True)
        r.Save(str(main_rdk), station(r))
        assert main_rdk.is_file()
        count = apply_map(r)
        assert not contacts(r) and not bounds(r, physical_items(r))
        assert len(r.ItemList()) == 170
        bboxes = {name: item(r, name).setParam("BoundingBox") for name in PHYSICAL_NAMES}
        finished = read("Finished_Product_With_Screws_Transfer.json")
        note = {
            "status": "PASS_SCOPED_LOCAL_SIMULATION",
            "station": str(main_rdk),
            "robodk_version": r.Version(),
            "workspace_mm": {"x": [0, 12200], "y": [-1215, 1215], "z": [0, 2590]},
            "before_xyz_yaw_deg": {name: pose_info(matrix) for name, matrix in baseline.items()},
            "after_xyz_yaw_deg": {name: pose_info(current[name]) for name in baseline},
            "equipment": summary(current, bboxes),
            "static_bounds_violations": [],
            "collision_map_pairs": count,
            "static_reported_contacts": [],
            "waiting_poses_outside_shared_zone": safe,
            "replay": checks,
            "internal_product_cad_contacts": len(finished["internal_contacts"]),
            "scope": "Local offline motion replays and staged belt feeds. Complete sequential and concurrent assembly, fastening and payload remain unverified.",
        }
        write(log_dir / "Layout_Validation.json", note)
        write(PROJECT / "config" / "robots.yaml", old_robots)
        write(PROJECT / "config" / "safety_zones.yaml", zone_cfg)
        write(PROJECT / "data" / "Infeed_Allocation.json", components)
        save_position_table(baseline, current)
        print(json.dumps(note, ensure_ascii=False, indent=2), flush=True)
    finally:
        r.Disconnect()


if __name__ == "__main__":
    main()
