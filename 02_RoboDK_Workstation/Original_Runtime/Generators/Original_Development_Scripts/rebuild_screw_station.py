"""Install the shortened outfeed and three indexed screw tracks in the local copy."""
import itertools
import json
from pathlib import Path
import sys

PROJECT = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(PROJECT / "scripts"))
from repair_common import *
from collision_validator import apply_map, bounds, contacts, physical_items

REMOVED = (
    "RA1_Input_Buffer_CONCEPT", "RA2_Input_Buffer_CONCEPT",
    "Conveyor_A_Infeed_Spare_CarrierPlate_ON_FLOOR", "Conveyor_B_Infeed_Spare_CarrierPlate_ON_FLOOR",
)


def geometry(r, name, groups):
    shapes = []
    for color, boxes in groups:
        mesh = np.vstack([box_mesh(size, at) for size, at in boxes])
        shapes.extend([Mat(mesh.tolist()).tr(), list(color)])
    obj = r.AddShape(shapes)
    obj.setName(name)
    return obj


def linear_axis(r, name, shape_obj, parent, world_min, rotation, travel):
    # The visual base is fixed. RoboDK's prismatic axis moves the flange descendants.
    robot = r.BuildMechanism(MAKE_ROBOT_1T, [shape_obj, None], [], [0], [0], [1], [0], [travel],
                             rotation, eye(4), name)
    assert robot.Valid()
    frame = robot.Parent()
    frame.setName(name + "_Base")
    frame.setParent(parent)
    frame.setPoseAbs(transl(*world_min))
    frame.setVisible(False)
    robot.setVisible(True, False)
    if shape_obj.Valid():
        surviving = r.Item(shape_obj.Name(), ITEM_TYPE_OBJECT)
        if surviving.Valid() and surviving == shape_obj:
            surviving.Delete()
    return robot


def recreate_output(r):
    name = "Conveyor_Output"
    old = item(r, name)
    layout = item(r, name + "_Layout")
    carrier = item(r, name + "_Carrier")
    position = carrier.PoseAbs()
    carrier.setParentStatic(layout)
    old.Parent().Delete()
    deck = geometry(r, "Outfeed_Build_Geometry", [
        ((0.11, 0.18, 0.27, 1), [([1200, 360, 20], [0, 0, 0])]),
        ((0.72, 0.76, 0.78, 1), [([1200, 22, 55], [0,y,-28]) for y in (-191,191)] +
         [([45,45,740], [x,y,-370]) for x,y in itertools.product((-528, 528),(-158,158))] +
         [([1100,30,32],[0,y,-510]) for y in (-158,158)]),
    ])
    new = linear_axis(r, name, deck, layout, [0,0,0], roty(pi/2), 830)
    r.Update()
    bb = new.setParam("BoundingBox")
    location = new.Parent().PoseAbs()
    location.setPos((np.asarray(location.Pos()) + [2320 - bb["min"][0], -373 - bb["min"][1], 750 - bb["max"][2]]).tolist())
    new.Parent().setPoseAbs(location)
    carrier.setParent(new)
    carrier.setPose(eye(4))
    r.Update()
    carrier.setPose(invH(carrier.PoseAbs()) * position)
    new.setSpeedJoints(100)
    r.Update()
    bb = new.setParam("BoundingBox")
    assert np.allclose(bb["size"], [1200,404,750], atol=.01), bb
    assert np.allclose(carrier.PoseAbs().rows, position.rows, atol=1e-7)
    return new, bb


def screw_tracks(r):
    inventory = item(r, "Connecting_Screw_Inventory_CONCEPT")
    rows = read("External_Screw_Inventory.json")
    inventory.setPoseAbs(eye(4))
    r.Update()
    z = 800.0
    support = geometry(r, "Screw_Infeed_Support_Frame", [
        ((.31,.35,.38,1), [([270,36,24],[1700,y,748]) for y in (-975,-610)] +
         [([32,32,740],[x,y,370]) for x,y in itertools.product((1590,1810),(-975,-610))] +
         [([28,395,25],[x,-792.5,350]) for x in (1590,1810)]),
    ])
    support.setParentStatic(inventory)
    specs = []
    for bit, x, slot in ((3,1600,5.0), (4,1700,6.0), (5,1800,7.0)):
        group = [row for row in rows if row["hex_bit_mm"] == bit]
        stroke = 27 + 22 * (len(group)-1)
        frame = item(r, f"BitStation_H{bit}_FRAME")
        item(r, f"Kolver020043_H{bit}_CONCEPT_NOT_VENDOR_DIMENSIONS").Delete()
        item(r, f"H{bit}_Bit_1_4_Interface_CONCEPT").Delete()
        frame.setParentStatic(inventory)
        frame.setPoseAbs(transl(x, -548, z))
        frame.setName(f"Screw_Infeed_H{bit}_Pick")
        frame.setParam("BIT_PRESENT", "0")
        frame.setVisible(False)
        width = 42.0
        shoulder = (width-slot)/2
        rail_length = 490
        rail = geometry(r, f"H{bit}_Build_Geometry", [
            ((0.94, .68, .25, 1), [
                ([shoulder, rail_length, 32], [s*(slot+shoulder)/2, 0, -16]) for s in (-1, 1)
            ]),
            ((.69,.49,.17,1), [([width, rail_length, 8], [0,0,-36])]),
        ])
        name = f"Screw_Infeed_H{bit}_Index"
        axis = linear_axis(r, name, rail, inventory, [0,0,0], rotx(-pi/2), stroke)
        r.Update()
        bb = axis.setParam("BoundingBox")
        delta = [x-(bb["min"][0]+bb["max"][0])/2, -1030-bb["min"][1], z-bb["max"][2]]
        axis.Parent().setPoseAbs(transl(*delta) * axis.Parent().PoseAbs())
        axis.setSpeedJoints(30)
        for i, row in enumerate(group):
            screw = item(r, row["rdk_name"])
            screw.setParent(axis)
            head_z = z + row["head_height_mm"] + .25
            pose = transl(x, -575 - 22*i, head_z) * roty(pi/2)
            screw.setPose(eye(4))
            r.Update()
            screw.setPose(invH(screw.PoseAbs()) * pose)
            screw.setVisible(True, False)
            row["inventory_world_pose"] = pose.rows
            row["inventory_parent"] = axis.Name()
            row["feed_pick_frame"] = frame.Name()
        specs.append({"axis":name, "bit_mm":bit, "slot_width_mm":slot, "rail_length_mm":rail_length,
                      "first_index_mm":27, "pitch_mm":22, "max_travel_mm":stroke,
                      "first_pick_xyz":frame.PoseAbs().Pos(), "screws": [row["rdk_name"] for row in group]})
    return rows, specs


def extend_map(r, axes, screw_rows):
    model = read("Integrated_Collision_Map.json")
    names = {o.Name() for o in r.ItemList()}
    rows = [row for row in model["rows"] if row[0] in names and row[1] in names]
    existing = {frozenset(((a,i),(b,j))) for a,b,i,j,_,_ in rows}
    new_axes = {spec["axis"] for spec in axes}
    new_names = new_axes | {"Screw_Infeed_Support_Frame"}
    screw_axis = {p["rdk_name"]: p["inventory_parent"] for p in screw_rows}
    links = []
    for o in physical_items(r):
        dof = 0 if o.Type()!=ITEM_TYPE_ROBOT else (6 if o.Name()=="RA1_RobotiQ_2F85_Mechanism" or len(o.Joints().list())==6 else 1)
        links.extend((o.Name(),i) for i in range(dof+1))
    for (a,i),(b,j) in itertools.combinations(links,2):
        if not ({a,b} & new_names) or frozenset(((a,i),(b,j))) in existing:
            continue
        pair = {a,b}
        support_contact = ("Floor_Concept" in pair and "Screw_Infeed_Support_Frame" in pair) or (
            "Screw_Infeed_Support_Frame" in pair and bool(pair & new_axes))
        same_axis = a==b and abs(i-j)==1
        reason = "Screw track and stand mounting interface" if support_contact else (
            "Adjacent mechanism links" if same_axis else "Geometry checked including screw-to-slot clearance")
        rows.append([a,b,i,j,int(not (support_contact or same_axis)),reason])
    model["rows"] = rows
    model["enabled"] = sum(row[4] for row in rows)
    dump("Integrated_Collision_Map.json", model)
    return len(rows)


def main():
    assert PROJECT.parents[1].name == "SB_IAR_ScrewFeed" and CFG["api_port"] == 20502
    if "--reload" in sys.argv:
        r0 = Robolink(robodk_ip="127.0.0.1", port=20502)
        try:
            assert r0.RunMode()==RUNMODE_SIMULATE
            assert_package_path(r0)
            station(r0)
            r0.CloseStation()
            r0.AddFile(str(PROJECT / "Group14_3Robot_Repaired.rdk"))
        finally:
            r0.Disconnect()
    r = connect()
    r.Render(False)
    try:
        for name in REMOVED:
            obj = item(r, name)
            assert not obj.Childs()
            obj.Delete()
        out, bb = recreate_output(r)
        rows, specs = screw_tracks(r)
        dump("External_Screw_Inventory.json", rows)
        count = extend_map(r, specs, rows)
        assert apply_map(r) == count
        failures = bounds(r, physical_items(r))
        pairs = contacts(r)
        print("Station geometry", bb, "collision map", count, "out of bounds", failures, "contacts", pairs, flush=True)
        assert not failures and not pairs
        dump("Screw_Infeed_Configuration.json", {"scope":"Concept geometry and kinematic indexing; tool pickup pending.",
             "tracks":specs,"outfeed_bounds":bb,"outfeed_travel_mm":830,"removed":list(REMOVED),"collision_map_pairs":count})
        r.Render(True)
        r.Save(str(PROJECT / "Group14_3Robot_Repaired.rdk"), station(r))
        apply_map(r)
        assert not contacts(r)
    finally:
        r.Render(True)
        r.Disconnect()


if __name__ == "__main__":
    main()
