"""Pre-screen FR5 entry/exit motions around the reassembled product."""
import json
import pathlib
import sys

import numpy as np
from trial_layout import PROJECT, apply_trial, get_baseline
from layout_screen import limit_vectors, solve
from collision_validator import apply_map, bounds, contacts, physical_items
from repair_common import Mat, connect, eye, invH, item, read, station, update


def main():
    source_data = pathlib.Path(sys.argv[2]) / "data"
    baseline_product = json.loads((source_data / "Finished_Product_With_Screws_Transfer.json").read_text(encoding="utf-8"))
    targets = {row["label"]: Mat(row["target_world"]) for row in baseline_product["motions"] if "target_world" in row}
    past_rows = json.loads(pathlib.Path(__file__).with_name("layout_screen.json").read_text())["RA2_FR5"]
    r = connect()
    specs = read("Final_CAD_Poses.json")
    hosts = {entry["name"]: Mat(entry["pose"]) for entry in specs}
    for screw in read("External_Screw_Inventory.json"):
        specs.append({"name": screw["rdk_name"], "pose": (hosts[screw["group"]] * Mat(screw["native_transform"])).rows})
    robot = item(r, "RA2_FR5")
    home = np.asarray(robot.Joints().list())
    tcp = robot.PoseTool()
    limits = limit_vectors(robot)
    source = {
        spec["name"]: (item(r, spec["name"]).Parent(), item(r, spec["name"]).Pose(), item(r, spec["name"]).Visible())
        for spec in specs
    }
    names_in_product = set(source)
    fixture = item(r, "Central_Fixture_Product_Datum")
    root = item(r, "Finished_Product_Transport_CAD_Test_Frame")
    previous = get_baseline(r)
    output = []
    r.Render(False)
    try:
        # Keep the 150 mm lateral shift, and use a shorter X shift to preserve
        # separation between the belts and the central assembly.
        candidates = [p for p in past_rows if p["belt_dy"] == 150 and p["belt_dx"] in {-150, -100, -50, 0}]
        buckets = {}
        for row in candidates:
            key = (row["x"], row["y"], row["yaw_deg"])
            if key not in buckets:
                buckets[key] = []
            buckets[key].append(row)
        best = sorted(buckets, key=lambda key: buckets[key][0]["estimated_joint_seconds"])
        sample = best[:24] + [
            key for key in best[24:] if key[0] in {2350, 2400, 2450} and key[1] in {200, 250, 300}
        ]
        frame_names = {item(r, spec["name"]).Name() for spec in specs}
        off_internal = [(a, b, i, j) for a, b, i, j, _, _ in read("Integrated_Collision_Map.json")["rows"] if a in frame_names and b in frame_names]
        for x, y, yaw in sample:
            row = buckets[x, y, yaw][0]
            apply_trial(r, [row["belt_dx"], 150, 80, 150, 1690, 320, -15, x, y, yaw])
            try:
                full = apply_map(r)
                idle_contacts = contacts(r)
                if idle_contacts:
                    output.append({**row, "status": "IDLE_CONTACT", "contact": idle_contacts})
                    continue
                for spec in specs:
                    o = item(r, spec["name"])
                    o.setParent(root)
                    o.setPose(Mat(spec["pose"]))
                    o.setVisible(True)
                root.setPoseAbs(fixture.PoseAbs())
                # Maintain relative-motion checking. Exempt only rigid internal
                # product contact and the known fixture seating interface in this probe.
                apply_map(r)
                item_map = {o.Name(): o for o in r.ItemList()}
                pairs = [(a, b, i, j) for a, b, i, j in off_internal]
                pairs.append(("Base Plat", "Fixture_Carrier_CONCEPT", 0, 0))
                r.setCollisionActivePairList(
                    [0] * len(pairs), [item_map[a] for a, _, _, _ in pairs],
                    [item_map[b] for _, b, _, _ in pairs], [i for _, _, i, _ in pairs], [j for _, _, _, j in pairs],
                )
                other = contacts(r)
                if other:
                    output.append({**row, "status": "SETUP_CONTACT", "contact": other})
                    continue
                inv = invH(robot.PoseAbs())
                q_target = solve(robot, inv, tcp, targets["Finished_Lift"], limits, home, (1, -1))
                robot.setPoseFrame(robot.Parent())
                result = robot.MoveJ_Test(home.tolist(), q_target.tolist(), 2)
                hit = contacts(r) if result else []
                robot.setJoints(home.tolist())
                output.append({**row, "status": "APPROACH_CLEAR" if not result else "APPROACH_COLLISION", "contact": hit})
                if not result:
                    print("APPROACH_CLEAR", x, y, yaw, "belt X", row["belt_dx"], "score", row["estimated_joint_seconds"], flush=True)
            finally:
                robot.setJoints(home.tolist())
                for name, (parent, pose, visible) in source.items():
                    part = item(r, name)
                    part.setParent(parent)
                    part.setPose(pose)
                    part.setVisible(visible)
        path = pathlib.Path(__file__).with_name("layout_collision_screen.json")
        path.write_text(json.dumps(output, ensure_ascii=False, indent=2), encoding="utf-8")
        print({status: sum(row['status'] == status for row in output) for status in sorted({row["status"] for row in output})}, flush=True)
    finally:
        robot.setJoints(home.tolist())
        apply_map(r)
        r.Render(True)
        r.Disconnect()


if __name__ == "__main__":
    main()
