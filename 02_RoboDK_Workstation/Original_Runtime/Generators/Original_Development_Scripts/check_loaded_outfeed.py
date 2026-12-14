"""Replay outfeed with the completed transport snapshot, then reopen the main station."""
import json
from pathlib import Path
import sys
import time

project = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(project / "scripts"))
from repair_common import *
from collision_validator import apply_map, bounds, contacts, physical_items
from scoped_collision_map import ScopedCollisionMap

assert project.parents[1].name=="SB_IAR_ScrewFeed" and CFG["api_port"]==20502
snapshot=project/"data/FR5_Finished_With_Screws_Transfer_Completed.rdk"
main=project/"Group14_3Robot_Repaired.rdk"
result={"status":"IN_PROGRESS","snapshot":snapshot.name}
r=connect()
try:
    r.Render(False)
    r.CloseStation()
    loaded=r.AddFile(str(snapshot))
    assert loaded.Valid() and Path(r.getParam("PATH_OPENSTATION")).resolve()==snapshot.parent
    assert r.RunMode()==RUNMODE_SIMULATE
    plate=item(r,"Conveyor_Output_CarrierPlate_CONCEPT")
    root=item(r,"Finished_Product_Transport_CAD_Test_Frame")
    assert root.Parent()==plate
    cargo=root.Childs()
    assert len(cargo)==35
    axis=item(r,"Conveyor_Output")
    travel=read("Screw_Infeed_Configuration.json")["outfeed_travel_mm"]
    baseline=read("Finished_Product_With_Screws_Transfer.json")["internal_contacts"]
    exception=[("Base Plat",plate.Name(),0,0)]
    object_pose={o.Name():np.asarray(o.PoseAbs().rows) for o in cargo}
    try:
        with ScopedCollisionMap(r,[axis.Name()],"Loaded_Outfeed",exceptions=exception,baseline_contacts=baseline):
            min_xy=float("inf")
            for q in np.linspace(0,travel,math.ceil(travel/5)+1):
                axis.setJoints([float(q)])
                update(r)
                assert not bounds(r,[axis,plate,*cargo]),q
                for obj in (plate,*cargo):
                    bb=obj.setParam("BoundingBox")
                    min_xy=min(min_xy,bb["min"][0],bb["min"][1]+1215,12200-bb["max"][0],1215-bb["max"][1])
            axis.setJoints([0])
            code=axis.MoveJ_Test([0],[travel],5)
            assert code==0,(code,contacts(r))
            axis.setJoints([0])
            clock=r.SimulationTime()
            wall=time.perf_counter()
            axis.MoveJ([travel])
            elapsed=time.perf_counter()-wall
            clock_delta=r.SimulationTime()-clock
            assert not contacts(r)
            drift=max(float(np.max(abs(np.asarray(o.PoseAbs().rows)-
                (transl(travel,0,0)*Mat(object_pose[o.Name()].tolist())).rows))) for o in cargo)
            assert drift<1e-6,drift
            result.update(status="PASS",payload_objects=len(cargo),travel_mm=travel,workspace_samples=math.ceil(travel/5)+1,
                          min_xy_clearance_mm=min_xy,follow_error_mm=drift,collision_check=code,
                          motion_wall_s=elapsed,sim_clock_elapsed_s=clock_delta,simulation_ratio=r.SimulationSpeed(),
                          scope="Geometric transport of assembled snapshot on carrier. Rigid internal contacts and seating retained.")
    except Exception as error:
        result.update(status="FAIL",error=str(error))
        raise
finally:
    if Path(r.getParam("PATH_OPENSTATION")).resolve()==snapshot.parent:
        r.CloseStation()
    if Path(r.getParam("PATH_OPENSTATION")).resolve()!=main.parent:
        assert r.AddFile(str(main)).Valid()
    assert_package_path(r)
    station(r)
    apply_map(r)
    result["main_reset_contacts"]=contacts(r)
    result["main_reset_bounds"]=bounds(r,physical_items(r))
    dump("Loaded_Outfeed_Validation.json",result)
    r.Render(True)
    r.Disconnect()
print(json.dumps(result,ensure_ascii=False),flush=True)
assert not result["main_reset_contacts"] and not result["main_reset_bounds"]
