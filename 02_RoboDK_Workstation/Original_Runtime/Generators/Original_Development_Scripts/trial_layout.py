"""Apply and screen a geometry trial only in the port-20501 simulation copy."""
import json
import pathlib
import sys

PROJECT = pathlib.Path(sys.argv[1]).resolve()
sys.path.insert(0, str(PROJECT / "scripts"))

import numpy as np
from collision_validator import apply_map, bounds, contacts, physical_items
from repair_common import CFG, connect, item, read, rotz, station, transl

FRAMES = ("Conveyor_A_Infeed_Layout", "Conveyor_B_Infeed_Layout", "RA1_PiPER_Base", "RA2_FR5_Base")
PEDESTALS = ("RA1_PiPER_Pedestal_CONCEPT", "RA2_FR5_Pedestal_CONCEPT")
TRIAL_BASELINE = pathlib.Path(__file__).with_name("layout_trial_baseline.json")


def get_baseline(link):
    if TRIAL_BASELINE.exists():
        return json.loads(TRIAL_BASELINE.read_text(encoding="utf-8"))
    baseline = {name: item(link, name).PoseAbs().rows for name in FRAMES + PEDESTALS}
    TRIAL_BASELINE.write_text(json.dumps(baseline, indent=2), encoding="utf-8")
    return baseline


def apply_trial(link, offsets):
    from robodk.robomath import Mat

    a_dx, a_dy, b_dx, b_dy, piper_x, piper_y, piper_yaw, fr5_x, fr5_y, fr5_yaw = offsets
    baseline = get_baseline(link)
    for name, dx, dy in ((FRAMES[0], a_dx, a_dy), (FRAMES[1], b_dx, b_dy)):
        item(link, name).setPoseAbs(transl(dx, dy, 0) * Mat(baseline[name]))
    for name, pedestal, x, y, yaw in (
        (FRAMES[2], PEDESTALS[0], piper_x, piper_y, piper_yaw),
        (FRAMES[3], PEDESTALS[1], fr5_x, fr5_y, fr5_yaw),
    ):
        angle = np.deg2rad(yaw)
        old_base = Mat(baseline[name])
        new_base = transl(x, y, old_base[2, 3]) * rotz(angle)
        from robodk.robomath import invH

        item(link, name).setPoseAbs(new_base)
        item(link, pedestal).setPoseAbs(new_base * invH(old_base) * Mat(baseline[pedestal]))
    link.Update()


def main():
    assert CFG["api_port"] == 20501 and "SB_IAR_Layout_Optimized" in PROJECT.parts
    offsets = [float(x) for x in sys.argv[2:12]]
    r = connect()
    try:
        get_baseline(r)
        r.Render(False)
        apply_trial(r, offsets)
        pair_count = apply_map(r)
        failed = bounds(r, physical_items(r))
        contact_list = contacts(r)
        reach = {
            "collision_pairs": len(contact_list),
            "contacts": contact_list,
            "boundary_violations": failed,
            "collision_map_pairs": pair_count,
        }
        print(json.dumps(reach, ensure_ascii=False), flush=True)
        if "save" in sys.argv and not failed and not contact_list:
            r.Save(str(PROJECT / "Group14_3Robot_Repaired.rdk"), station(r))
            apply_map(r)
        return bool(contact_list or failed)
    finally:
        r.Render(True)
        r.Disconnect()


if __name__ == "__main__":
    sys.exit(main())
