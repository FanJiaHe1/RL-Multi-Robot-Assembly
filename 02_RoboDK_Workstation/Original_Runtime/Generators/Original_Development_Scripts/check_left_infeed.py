"""Check synchronised B-belt travel up to the last configured pick position."""
import json
from pathlib import Path
import sys

from trial_layout import PROJECT
from collision_validator import apply_map, bounds, contacts, physical_items
from repair_common import connect, item, read, transl
from scoped_collision_map import ScopedCollisionMap
import numpy as np


def main():
    side = sys.argv[2]
    assert side in {"A", "B"}
    name = f"Conveyor_{side}_Infeed"
    rows = [row for row in read("Infeed_Allocation.json") if row["conveyor"] == name]
    r = connect()
    r.Render(False)
    belt = item(r, name)
    objects = [item(r, row["name"]) for row in rows]
    start = belt.Joints().list()
    assert start == [0.0]
    poses = {o.Name(): o.PoseAbs() for o in objects}
    check = {"status": "IN_PROGRESS", "stages": [], "step_mm": 5.0, "axis": belt.Name()}
    restored_visibility = {obj.Name(): obj.Visible() for obj in objects}
    # Test each section with all parts still due at that section. Parts
    # already picked are removed from the conveyor by the assembly order.
    rows.sort(key=lambda row: row["pick_axis_mm"])
    axis_sign = -1 if side == "A" else 1
    lo, hi = belt.JointLimits()[:2]
    try:
        baseline_map = read("Integrated_Collision_Map.json")["rows"]
        lookup = {obj.Name(): obj for obj in r.ItemList()}
        previous = 0.0
        for row in rows:
            end = float(row["pick_axis_mm"])
            assert lo.list()[0] <= previous <= end <= hi.list()[0]
            stationary = set(row["name"] for row in rows if float(row["pick_axis_mm"]) < previous + 0.001)
            remaining = [obj for obj in objects if obj.Name() not in stationary]
            belt.setJoints([previous])
            apply_map(r)
            disabled = [(a, b, i, j) for a, b, i, j, active, _ in baseline_map if active and stationary.intersection((a, b))]
            if disabled:
                r.setCollisionActivePairList([0] * len(disabled), [lookup[a] for a, _, _, _ in disabled],
                                             [lookup[b] for _, b, _, _ in disabled], [i for _, _, i, _ in disabled],
                                             [j for _, _, _, j in disabled])
            for obj in objects:
                obj.setVisible(obj.Name() not in stationary)
            # Ignore retired stock only in the diagnostic stage. Stock is
            # restored without changing CAD or saving the simulated staging.
            step_count = 0
            min_belt_xy_mm = float("inf")
            for q in np.linspace(previous, end, int(np.ceil((end - previous) / 5)) + 1):
                belt.setJoints([float(q)])
                r.Update()
                bad = bounds(r, [belt, *remaining])
                if bad:
                    raise RuntimeError((float(q), "workspace boundary", bad))
                for obj in [belt, *remaining]:
                    bb = obj.setParam("BoundingBox")
                    min_belt_xy_mm = min(min_belt_xy_mm, bb["min"][0], bb["min"][1] + 1215,
                                        12200 - bb["max"][0], 1215 - bb["max"][1])
                step_count += 1
            belt.setJoints([previous])
            code = belt.MoveJ_Test([previous], [end], 5)
            if code != 0:
                raise RuntimeError(("belt path did not pass", row["name"], code, contacts(r)))
            belt.setJoints([previous])
            belt.setSpeedJoints(100)
            belt.MoveJ([end])
            r.Update()
            delta = transl(axis_sign * end, 0, 0)
            error = max(float(np.max(abs(np.asarray(obj.PoseAbs().rows) - (delta * poses[obj.Name()]).rows))) for obj in remaining)
            assert error < 0.001 and not contacts(r)
            check["stages"].append({"up_to_part": row["name"], "from_mm": previous, "to_mm": end, "bounds_samples": step_count,
                                    "min_xy_boundary_clearance_mm": min_belt_xy_mm, "follow_error_mm": error, "path_result": code})
            previous = end
        check["status"] = "PASS"
    except Exception as error:
        check.update(status="FAIL", error=str(error))
        raise
    finally:
        belt.setJoints(start)
        for obj in objects:
            obj.setVisible(restored_visibility[obj.Name()])
        apply_map(r)
        check["reset_contacts"] = contacts(r)
        r.Render(True)
        r.Disconnect()
        output = PROJECT.parents[1] / "Local_Validation" / f"Infeed_{side}_Staged_Travel.json"
        output.write_text(json.dumps(check, ensure_ascii=False, indent=2), encoding="utf-8")
        print(check, flush=True)


if __name__ == "__main__":
    main()
