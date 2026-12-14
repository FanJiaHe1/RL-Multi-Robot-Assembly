"""Validate the consecutive index positions with simulated removal at each pick."""
import json
from pathlib import Path
import sys

project=Path(sys.argv[1]).resolve()
sys.path.insert(0,str(project/"scripts"))
from repair_common import *
from collision_validator import apply_map,bounds,contacts
from scoped_collision_map import ScopedCollisionMap

assert project.parents[1].name=="SB_IAR_ScrewFeed" and CFG["api_port"]==20502
r=connect()
top=station(r)
cfg=read("Screw_Infeed_Configuration.json")
result={"scope":"Geometric staged indexing. Test emulates prior pickup by parking consumed stock outside the assembly area; no RA3 dispatch.",
        "status":"IN_PROGRESS","lanes":[]}
r.Render(False)
try:
    apply_map(r)
    assert not contacts(r)
    for lane in cfg["tracks"]:
        axis=item(r,lane["axis"])
        assert axis.Joints().list()==[0.]
        queue=[item(r,n) for n in lane["screws"]]
        original={o.Name():o.Pose() for o in queue}
        rows=[]
        previous=0.
        try:
            for i,screw in enumerate(queue):
                end=float(lane["first_index_mm"]+i*lane["pitch_mm"])
                with ScopedCollisionMap(r,[axis.Name()],"Queue_H"+str(lane["bit_mm"])):
                    rc=axis.MoveJ_Test([previous],[end],5)
                    if rc: raise RuntimeError((lane["axis"],i,rc,contacts(r)))
                    axis.setJoints([previous])
                    axis.MoveJ([end])
                    update(r)
                    pos=screw.PoseAbs().Pos()
                    assert np.allclose(pos[:2],lane["first_pick_xyz"][:2],atol=1e-6)
                    assert not bounds(r,[axis,*queue[i:]]) and not contacts(r)
                rows.append({"screw":screw.Name(),"start_mm":previous,"end_mm":end,"head_xyz_mm":pos,"path_result":rc})
                # Represent the inventory change only. Keep all physical collision pairs.
                screw.setParent(top)
                screw.setPose(transl(6500+25*i,-850,810)*roty(pi/2))
                previous=end
            result["lanes"].append({"bit_mm":lane["bit_mm"],"count":len(rows),"steps":rows,"status":"PASS"})
            print("Queue passed H",lane["bit_mm"],len(rows),flush=True)
        finally:
            axis.setJoints([0])
            for screw in queue:
                screw.setParent(axis)
                screw.setPose(original[screw.Name()])
            apply_map(r)
            assert not contacts(r)
    result["status"]="PASS"
finally:
    result["reset_contacts"]=contacts(r)
    dump("Screw_Queue_Validation.json",result)
    r.Render(True)
    r.Disconnect()
