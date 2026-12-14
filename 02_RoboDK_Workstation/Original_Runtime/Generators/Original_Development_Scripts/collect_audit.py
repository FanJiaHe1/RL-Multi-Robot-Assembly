"""Collect live station metadata and instrument approved local replay scripts."""
import csv
import json
import math
import os
from pathlib import Path
import runpy
import sys
import time

PROJECT = Path(sys.argv[1]).resolve()
DEST = PROJECT.parents[1] / "rl_preparation"
RAW = DEST / "raw_data"
RAW.mkdir(parents=True, exist_ok=True)
sys.path.insert(0, str(PROJECT / "scripts"))

import numpy as np
from robodk.robolink import Item, INS_TYPE_MOVE, MOVE_TYPE_JOINT, MOVE_TYPE_LINEAR
from repair_common import CFG, Mat, connect, item, read, invH, ITEM_TYPE_ROBOT, ITEM_TYPE_TARGET, ITEM_TYPE_PROGRAM, ITEM_TYPE_PROGRAM_PYTHON
from collision_validator import apply_map, contacts, physical_items, bounds

NA = "NA"
ARMS = ("RA1_PiPER", "RA2_FR5", "RA3_PiPER")
SCRIPTS = {
    "validate_gripper_migration": ("Migration_Gripper_Replay.json", "GRIPPER_REPLAY_PASS"),
    "validate_right_infeed_segment": ("Right_Infeed_Path_Validation.json", "PASS_130MM_INFEED_TRANSPORT"),
    "validate_fr5_base_transfer": ("FR5_Base_Transfer_After_Repair.json", "GEOMETRIC_BASE_TRANSFER_PASS_CONDITIONAL"),
    "validate_finished_with_screws_transfer": ("Finished_Product_With_Screws_Transfer.json",
        "TRANSPORT_WITH_26_SCREWS_PASS_CONDITIONAL_INTERNAL_FIT_AND_PAYLOAD_UNVERIFIED"),
}


def csv_write(path, rows, headers=None):
    headers = headers or list(dict.fromkeys(key for row in rows for key in row))
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=headers, restval=NA)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: json.dumps(value, ensure_ascii=False) if isinstance(value,(dict,list,tuple))
                             else NA if value is None else value for key,value in row.items()})


def inventory():
    r=connect()
    output={"RoboDK":r.Version(),"runmode":r.RunMode(),"ratio":r.SimulationSpeed(),
            "path":r.getParam("PATH_OPENSTATION"),"parameter_keys":[k for k,*_ in r.getParams()]}
    objects=[]; robots=[]; targets=[]; programs=[]; instructions=[]
    try:
        tree=r.ItemList()
        for obj in tree:
            name=obj.Name()
            typ=obj.Type()
            parent=obj.Parent()
            parent_name=parent.Name() if parent.Valid() else NA
            owner=NA
            cursor=obj
            while cursor.Valid() and cursor.Type()!=1:
                if cursor.Type()==ITEM_TYPE_ROBOT:
                    owner=cursor.Name()
                    break
                cursor=cursor.Parent()
            entry=dict(name=name,item_id=str(obj.item),item_type=typ,parent=parent_name,
                       reference_frame=parent_name,associated_robot_or_mechanism=owner,
                       source_file="Embedded RDK; original geometry source unavailable per item",
                       visible=obj.Visible(),world_pose=obj.PoseAbs().rows,status="present")
            if typ==ITEM_TYPE_ROBOT:
                qs=obj.Joints().list()
                low,high,_=obj.JointLimits()
                robots.append(dict(name=name,item_id=str(obj.item),model={"RA1_PiPER":"AgileX PiPER","RA2_FR5":"FAIRINO FR5","RA3_PiPER":"AgileX PiPER"}.get(name,"Mechanism"),
                    model_evidence="Embedded item and robots.yaml; model label corroborated by source" if name in ARMS else "Station kinematic item",
                    axes=len(qs),units="deg" if len(qs)==6 else "mm",joints=qs,joint_min=low.list(),joint_max=high.list(),
                    base_frame=parent_name,base_world=entry["world_pose"],tcp=obj.PoseTool().rows,reference=obj.PoseFrame().rows))
            if typ==ITEM_TYPE_TARGET:
                robot=obj.getLink(ITEM_TYPE_ROBOT)
                targets.append({**entry,"joints":obj.Joints().list(),"associated_robot_or_mechanism":robot.Name() if robot.Valid() else owner,
                                "target_mode":"Joint" if obj.isJointTarget() else "Cartesian"})
            if typ in (ITEM_TYPE_PROGRAM,ITEM_TYPE_PROGRAM_PYTHON):
                linked=obj.getLink(ITEM_TYPE_ROBOT) if typ==ITEM_TYPE_PROGRAM else None
                prog=dict(program=name,item_id=str(obj.item),type="GUI" if typ==ITEM_TYPE_PROGRAM else "Python macro",parent=parent_name,
                          robot=linked.Name() if linked and linked.Valid() else NA,status="Legacy, excluded from live dispatch",
                          instruction_count=obj.InstructionCount() if typ==ITEM_TYPE_PROGRAM else NA)
                programs.append(prog)
                previous=None
                if typ==ITEM_TYPE_PROGRAM:
                    for i in range(obj.InstructionCount()):
                        label,kind,motion,joint,pose,joints=obj.Instruction(i)
                        values=None if joints is None else joints.list()
                        instructions.append(dict(source="GUI",program=name,robot=prog["robot"],instruction=i+1,label=label,
                            instruction_type=kind,motion={MOVE_TYPE_JOINT:"MoveJ",MOVE_TYPE_LINEAR:"MoveL"}.get(motion,"other"),
                            target_kind="joint" if joint else "cartesian" if pose else NA,start_joints=previous,end_joints=values,
                            end_target_pose=pose.rows if pose else None,status="Historical program; not executed"))
                        if kind==INS_TYPE_MOVE:
                            previous=values
            objects.append(entry)
        current = {spec["name"]: item(r,spec["name"]).PoseAbs().rows for spec in read("Infeed_Allocation.json")}
        output.update(item_count=len(tree), contacts=contacts(r), out_of_bounds=bounds(r,physical_items(r)),
                      arm_homes={name:item(r,name).Joints().list() for name in ARMS},component_stock_poses=current)
    finally:
        r.Disconnect()
    csv_write(RAW/"Station_Inventory.csv",objects)
    csv_write(RAW/"Robot_Configuration.csv",robots)
    for key in SCRIPTS:
        programs.append(dict(program=key,item_id=NA,type="External Python API",parent=NA,
                             source_file=f"Project/integrated_repair/scripts/{key}.py",status="Offline replay"))
    csv_write(RAW/"Program_Inventory.csv",programs)
    csv_write(RAW/"Robot_Targets.csv",targets,list(targets[0]) if targets else
              ["name","item_id","item_type","parent","reference_frame","associated_robot_or_mechanism","world_pose","joints","target_mode"])
    (RAW/"GUI_Program_Instructions.json").write_text(json.dumps(instructions,ensure_ascii=False,indent=2),encoding="utf-8")
    (RAW/"Station_Snapshot.json").write_text(json.dumps(output,ensure_ascii=False,indent=2),encoding="utf-8")
    print("Station inventory:", len(objects), "items,",len(targets),"targets,",len(programs),"program sources.",flush=True)


def ramp_time(distance,speed,accel):
    if speed<=0 or accel<=0:
        return None
    return 2*math.sqrt(distance/accel) if distance<=speed**2/accel else distance/speed+speed/accel


def measure(key, repetition):
    outcomes=[]
    speed_by_item={}
    installed={}
    motion_names=("MoveJ","MoveL")
    run_id=f"{key}-{repetition}"
    result_file, expected=SCRIPTS[key]
    path=PROJECT/"data"/result_file
    before=path.stat().st_mtime_ns if path.exists() else 0
    r=connect()
    try:
        apply_map(r)
        start_pose=([item(r,n).Joints().list() for n in ARMS],
                    [item(r,x["name"]).PoseAbs().rows for x in read("Infeed_Allocation.json")])
        assert not contacts(r) and not bounds(r,physical_items(r))
    finally:
        r.Disconnect()

    def wrap_speed(method,original):
        def wrapped(self,*args,**kwargs):
            if method=="setSpeed":
                speed_by_item[self.item]=list(args)
            if method=="setSpeedJoints":
                previous=speed_by_item.get(self.item,[-1,-1,-1,-1])
                previous[1]=args[0]
                speed_by_item[self.item]=previous
            return original(self,*args,**kwargs)
        return wrapped

    def wrap_motion(method,original):
        def wrapped(obj,target,blocking=True):
            name=obj.Name()
            r=obj.link
            q0=obj.Joints().list()
            base=obj.PoseAbs()
            tcp=obj.PoseTool()
            ref=obj.PoseFrame()
            start_pos=base*obj.SolveFK(q0)*tcp if len(q0)==6 else None
            speeds=speed_by_item.get(obj.item,[-1,-1,-1,-1])
            record=dict(run_id=run_id,source="Python API",program=key,robot=name,instruction=len(outcomes)+1,
                        motion=method,start_joints=q0,target_argument=target.rows if isinstance(target,Mat) else target,
                        reference_frame=ref.rows,tcp=tcp.rows,linear_speed_mm_s=speeds[0] if speeds[0]>0 else None,
                        joint_speed=speeds[1] if speeds[1]>0 else None,linear_acceleration_mm_s2=speeds[2] if speeds[2]>0 else None,
                        joint_acceleration=speeds[3] if speeds[3]>0 else None,rounding=NA,ratio=r.SimulationSpeed(),
                        start_tcp_world=start_pos.rows if start_pos else None,
                        source_file=f"Project/integrated_repair/scripts/{key}.py",
                        timestamp_sim_start_s=r.SimulationTime())
            outcomes.append(record)
            t=time.perf_counter()
            try:
                ret=original(obj,target,blocking)
            except Exception:
                record["status"]="ERROR"
                raise
            record.update(wall_s=time.perf_counter()-t,timestamp_sim_end_s=r.SimulationTime(),end_joints=obj.Joints().list(),status="EXECUTED")
            record["sim_clock_elapsed_s"]=record["timestamp_sim_end_s"]-record["timestamp_sim_start_s"]
            q1=record["end_joints"]
            delta=abs(np.array(q1)-q0)
            if start_pos:
                end_pos=base*obj.SolveFK(q1)*tcp
                record["end_tcp_world"]=end_pos.rows
                record["joint_abs_changes_deg"]=delta.tolist()
                if method=="MoveL":
                    distance=math.dist(start_pos.Pos(),end_pos.Pos())
                    record["motion_estimate_s"]=ramp_time(distance,speeds[0],speeds[2])
                else:
                    samples=np.linspace(q0,q1,max(2,math.ceil(max(delta)/2)+1))
                    poses=np.array([(obj.SolveFK(q.tolist())*tcp).Pos() for q in samples])
                    distance=float(np.linalg.norm(np.diff(poses,axis=0),axis=1).sum())
                    record["motion_estimate_s"]=ramp_time(float(max(delta)),speeds[1],speeds[3])
                record["tcp_distance_mm"]=distance
            elif len(delta)==1:
                record["linear_travel_mm"]=float(delta[0])
            return ret
        return wrapped

    for method in (*motion_names,"setSpeed","setSpeedJoints"):
        original=getattr(Item,method)
        installed[method]=original
        setattr(Item,method,wrap_motion(method,original) if method in motion_names else wrap_speed(method,original))
    t0=time.perf_counter()
    error=None
    try:
        runpy.run_path(str(PROJECT/"scripts"/f"{key}.py"),run_name="__main__")
    except Exception as exc:
        error=str(exc)
    finally:
        for method,original in installed.items():
            setattr(Item,method,original)
    replay_wall=time.perf_counter()-t0
    r=connect()
    try:
        apply_map(r)
        reset=[item(r,n).Joints().list() for n in ARMS]
        reset2=[item(r,x["name"]).PoseAbs().rows for x in read("Infeed_Allocation.json")]
        reset3=all(np.allclose(item(r,x["rdk_name"]).PoseAbs().rows,x["inventory_world_pose"],atol=1e-7,rtol=0)
                   and item(r,x["rdk_name"]).Parent().Name()==x["inventory_parent"] for x in read("External_Screw_Inventory.json"))
        reset_ok=np.allclose(reset,start_pose[0],atol=1e-7,rtol=0) and np.allclose(reset2,start_pose[1],atol=1e-7,rtol=0) and reset3 and not contacts(r)
    finally:
        r.Disconnect()
    evidence=json.loads(path.read_text(encoding="utf-8"))
    fresh=path.stat().st_mtime_ns>before
    passed=fresh and error is None and evidence.get("status")==expected and reset_ok
    for row in outcomes:
        row["verification"]="Geometric replay passed" if passed else "Review run outcome"
    result=dict(run_id=run_id,program=key,wall_total_s=replay_wall,simulation_ratio=outcomes[0]["ratio"] if outcomes else None,
                status=evidence.get("status") if fresh else "STALE",reset_ok=bool(reset_ok),pass_scoped=bool(passed),
                evidence=f"Project/integrated_repair/data/{result_file}",error=error)
    (RAW/f"{run_id}.json").write_text(json.dumps({"run":result,"motions":outcomes,"result":evidence},ensure_ascii=False,indent=2),encoding="utf-8")
    print("Recorded",result,flush=True)
    return passed


if __name__=="__main__":
    assert CFG["api_host"]=="127.0.0.1" and CFG["api_port"]==20502 and PROJECT.parents[1].name=="SB_IAR_ScrewFeed"
    if sys.argv[2]=="inventory":
        inventory()
    else:
        sys.exit(not measure(sys.argv[2],sys.argv[3]))
