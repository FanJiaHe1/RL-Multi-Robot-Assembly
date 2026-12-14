"""Independently test first screw presentation and product carrier travel."""
import sys
from pathlib import Path
import time

ROOT_COPY = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(ROOT_COPY / "scripts"))
from repair_common import *
from collision_validator import apply_map, bounds, contacts, physical_items
from scoped_collision_map import ScopedCollisionMap


def sweep(r, axis, end, direction, carried, verify_endpoint):
    originals = [np.array(o.PoseAbs().rows) for o in carried]
    move_from = axis.Joints().list()
    assert move_from == [0.]
    n = math.ceil(end/5)
    min_clearance = float("inf")
    for q in np.linspace(0, end, n+1):
        axis.setJoints([float(q)])
        update(r)
        failures = bounds(r,[axis,*carried])
        if failures: raise RuntimeError(("workspace", q, failures))
        for o in [axis,*carried]:
            b = o.setParam("BoundingBox")
            min_clearance = min(min_clearance,b["min"][0],b["min"][1]+1215,12200-b["max"][0],1215-b["max"][1])
    axis.setJoints(move_from)
    with ScopedCollisionMap(r,[axis.Name()], "Index_" + axis.Name()):
        rc = axis.MoveJ_Test(move_from,[end],5)
        axis.setJoints(move_from)
        assert rc==0,(axis.Name(),rc)
        sim_start=r.SimulationTime()
        wall_start=time.perf_counter()
        axis.MoveJ([end])
        wall_elapsed=time.perf_counter()-wall_start
        sim_elapsed=r.SimulationTime()-sim_start
    collision = contacts(r)
    assert not collision,collision
    expected_delta = transl(*(end * np.array(direction)))
    error=max(float(np.max(np.abs(np.array(obj.PoseAbs().rows)-
                         (expected_delta * Mat(original.tolist())).rows))) for obj,original in zip(carried,originals))
    assert error<1e-6,error
    extra = verify_endpoint()
    return {"status":"PASS","axis":axis.Name(),"travel_mm":end,"step_mm":5,"samples":n+1,
            "path_result":rc,"follow_error_mm":error,"min_xy_clearance_mm":min_clearance,
            "motion_wall_s":wall_elapsed,"sim_clock_elapsed_s":sim_elapsed,"simulation_ratio":r.SimulationSpeed(),**extra}


def main():
    r=connect()
    r.Render(False)
    cfg=read("Screw_Infeed_Configuration.json")
    records=[]
    axes=[]
    try:
        assert not contacts(r)
        for spec in cfg["tracks"]:
            a=item(r,spec["axis"])
            axes.append(a)
            stock=[item(r,n) for n in spec["screws"]]
            def check():
                head = stock[0].PoseAbs().Pos()
                assert np.allclose(head[:2],spec["first_pick_xyz"][:2],atol=1e-7),head
                return {"first_screw":stock[0].Name(),"head_xyz_mm":head,"stock_count":len(stock)}
            records.append(sweep(r,a,spec["first_index_mm"],[0,1,0],stock,check))
            a.setJoints([0])
            apply_map(r)
        output=item(r,"Conveyor_Output")
        axes.append(output)
        plate=item(r,"Conveyor_Output_CarrierPlate_CONCEPT")
        def check_out():
            b=plate.setParam("BoundingBox")
            track=output.setParam("BoundingBox")
            assert b["max"][0]<track["max"][0] and b["min"][0]>track["min"][0]
            assert abs(b["min"][2]-track["max"][2])<.01
            return {"end_plate_bbox":b}
        records.append(sweep(r,output,cfg["outfeed_travel_mm"],[1,0,0],[plate],check_out))
    finally:
        for axis in axes: axis.setJoints([0])
        apply_map(r)
        final=contacts(r)
        assert not final,final
        dump("Conveyor_And_Screw_Index_Validation.json",
             {"checks":records,"status":"PASS" if len(records)==4 else "INCOMPLETE","reset_contacts":final,
              "scope":"Empty output carrier and first kinematic screw presentation in each lane."})
        r.Render(True)
        r.Disconnect()
    print(json.dumps(records,ensure_ascii=False),flush=True)


if __name__=="__main__":
    main()
