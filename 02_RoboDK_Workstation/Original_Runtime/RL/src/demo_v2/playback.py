"""Actual offline playback of compiled motion tracks and Attachment events."""
from .planner import apply_demo_layout,ROBOT_NAMES,TOOLS
from .trajectory import *
from src.assembly.first_feed import copied_helpers
from src.backends.robodk_backend import compare_snapshots
import time,traceback
from .concept_tool import ConceptExchange,driver_extension,driver_adapter
from .positioner import Positioner
from .parameters import parameter_hash
from .path_profile import joint_at

def play(root,events,result,rate=5,policy_label='baseline_fixed',partial=False,preload_assembled=False):
    from filelock import FileLock
    with FileLock(str(Path(root)/'.cache/v2_operation.lock'),timeout=0):
        return _play(root,events,result,rate,policy_label,partial,preload_assembled)

def _play(root,events,result,rate=5,policy_label='baseline_fixed',partial=False,preload_assembled=False):
    if not math.isfinite(rate) or rate<=0 or rate>10:raise ValueError('播放倍率必须在0到10之间')
    cache=read(DEMO/'data/trajectory_cache.json')
    if cache.get('parameter_hash')!=parameter_hash():raise RuntimeError('参数已变化，请先重新生成演示轨迹和模型时间，再新建实验。')
    if cache.get('geometry_code_hashes')!=geometry_code_hashes():raise RuntimeError('工具或轨迹模块已变化，请先重新生成并检查演示轨迹。')
    import yaml
    scenario=yaml.safe_load((Path(root)/'config/assembly_demo_v2_900s.yaml').read_text(encoding='utf-8'))
    action_names={a['action_id']:a['name'] for a in scenario['actions']}
    cache['actions'].update(cache.get('alternatives',{}))
    required=[action_names[e['action_id']] for e in events if not action_names[e['action_id']].startswith('SUPPLY_')]
    missing=[name for name in required if name not in cache['actions']]
    if missing:raise RuntimeError('动画尚未覆盖这些动作：'+','.join(missing)+'。模型训练结果不等同动画完成。')
    b=prepare();folder=result_folder('动画_'+policy_label);wall=time.perf_counter();log=[];attached={};installed=set();clamps=set();placements=set();inventory=32
    status='IN_PROGRESS';error=None
    with b.ownership():
        try:
            b.connect();before=b.reset()['snapshot'];r=b.link
            if preload_assembled:
                # Explicit diagnostic precondition, never a full assembly pass.
                from .planner import Planner
                with copied_helpers(b) as (c,v,s):
                    p=Planner(b,c,v,s);contact_rows=read(DEMO/'data/intended_contacts.json')
                    for task,action in cache['actions'].items():
                        if not task.startswith('OUTPUT'):p.restore_compiled_action(task,action,contact_rows)
                installed=set(cache['screws']);placements=set(cache['installed']);inventory=0
                clamps=set(scenario['required_internal_clamps'])
            else:apply_demo_layout(r)
            if cache.get('layout_sha256')!=sha256(DEMO/'data/layout_spec.json'):raise RuntimeError('轨迹缓存的布局版本不一致')
            items={x.Name():x for x in r.ItemList()};robots={k:items[n] for k,n in ROBOT_NAMES.items()}
            for k,rb in robots.items():rb.setPoseTool(items[TOOLS[k]]);rb.setPoseFrame(rb.Parent());rb.setSpeed(210,70,300,180)
            nr={k:NumericalRobot(rb) for k,rb in robots.items()}
            spindle=items['Screwdriver_Axis'];spindle_origin=spindle.Pose();exchange=ConceptExchange(r);positioner=Positioner(r)
            r.setParam('Demo_Bit_Mode','H3')
            r.ItemList(ITEM_TYPE_STATION)[0].setName('Assembly_Demo_v2_900s_SIMULATION_ONLY')
            frames=[x for x in r.ItemList(ITEM_TYPE_FRAME) if x.Visible()]
            for f in frames:f.setVisible(False)
            for obj in items.values():
                if obj.Type() in [ITEM_TYPE_TOOL,ITEM_TYPE_OBJECT] and obj.Visible():obj.setVisible(True,False)
            r.Command('ShowCoords','0');r.setSimulationSpeed(rate)
            target=[2010,80,980];camera=[3700,2100,3000]
            r.setViewPose(invH(point_Zaxis_2_pose(camera,[camera[i]-target[i] for i in range(3)],[0,0,1])))
            r.ShowRoboDK();r.Render(True);r.Update();r.Command('Snapshot',str(folder/'evidence/00_initial.png'));r.Save(str(DEMO/('Assembly_Demo_v2_900s_Output_Diagnostic_Initial.rdk' if preload_assembled else 'Assembly_Demo_v2_900s_Initial.rdk')))
            overview=r.ViewPose();first_screw=next(op['item'] for a in cache['actions'].values() for op in a['ops'] if op['kind']=='screw_complete')
            contact_config=read(DEMO/'data/intended_contacts.json');completed_tasks=[task for task in cache['actions'] if not task.startswith('OUTPUT')] if preload_assembled else [];logical=0.;max_frame_delta=0.;max_conveyor_delta=0.
            with copied_helpers(b) as (c,v,s):
                for event in sorted(events,key=lambda e:(e['start_process_s'],e['action_id'])):
                    name=action_names[event['action_id']]
                    if name.startswith('SUPPLY_'):
                        r.setParam('Demo_'+name+'_Ready','1')
                        log.append({'task':name,'kind':'supply_prepare','status':'MODEL_PREPARATION','model_start_s':event['start_process_s'],'model_end_s':event['end_process_s'],'note':'Indexing is included in each material macro; preparation is conceptual controller readiness'})
                        continue
                    action=cache['actions'][name]
                    contact_task=action.get('contact_task',name)
                    if not partial and abs(action['duration_s']-(event['end_process_s']-event['start_process_s']))>1e-6:raise RuntimeError('模型与动画宏时长不一致：'+name)
                    print(f'场景 assembly_demo_v2_900s | 装配动画 | 当前工序 {name} | 组件 {len(placements)}/9 | 螺钉 {len(installed)}/32 | 模型参考速度70% | 模型时间 {event["start_process_s"]:.2f}s | 实机时间未测量',flush=True)
                    v.apply_map(r)
                    for contact in contact_config:
                        if contact['task']==contact_task or (contact['task'] in completed_tasks and 'installed' in contact['phase']):
                            a,bb=contact['objects'];i,j=contact['links']
                            if a in items and bb in items:r.setCollisionActivePair(0,items[a],items[bb],i,j)
                    local=0.
                    for op in action['ops']:
                        started=time.perf_counter();kind=op['kind'];sec=op['duration_s']
                        entry={'task':name,'label':op.get('label',kind),'kind':kind,'model_start_s':event['start_process_s']+local,'model_end_s':event['start_process_s']+local+sec,'status':'STARTED'}
                        if kind in ['motion','axis']:
                            axis=items[op['axis']];q0=axis.Joints().list()
                            if max(abs(np.asarray(q0)-op['qs'][0]))>.1:raise RuntimeError('轨迹起点不一致 '+op['label'])
                            # Explicit joint targets do not invoke the failed RA3
                            # Cartesian solver. RA1/RA3 linear segments use only
                            # the numerical joint sequence. RA2 keeps native L/J.
                            # V2 displays exactly the cached continuous curve for
                            # every arm, so its timing and geometry stay aligned.
                            robot=op.get('robot');native=False
                            if native:
                                linear_speed=MODEL['approach_reference_speed_mm_s' if op.get('approach',True) else 'transfer_reference_speed_mm_s']*MODEL['speed_override']
                                axis.setSpeed(linear_speed,MODEL['joint_reference_speed_deg_s']*MODEL['speed_override'],MODEL['linear_acceleration_mm_s2'],MODEL['joint_acceleration_deg_s2'])
                                if robot=='RA2' and 'linear_sample_mm' in op:
                                    axis.MoveL(invH(axis.PoseAbs())*Mat(op['target']),blocking=False);entry['execution_backend']='NATIVE_MOVEL_RA2'
                                else:
                                    axis.MoveJ(op['qs'][-1],blocking=False);entry['execution_backend']='NATIVE_MOVEJ_EXPLICIT_JOINTS'
                                while axis.Busy():
                                    if time.perf_counter()-started>max(30,sec*3):axis.Stop();raise TimeoutError('原生关节动画超时')
                                    time.sleep(.05)
                            else:
                                qs=np.asarray(op['qs']);tangents=path_tangents(qs)
                                count=max(2,math.ceil(sec/rate*25)+1,math.ceil(float(np.sum(np.max(abs(np.diff(qs,axis=0)),axis=1)))/4)+1,25 if op.get('spindle_turns') else 2)
                                wall_duration=max(sec/rate,(count-1)/25)
                                previous=qs[0]
                                capture=op.get('spindle_turns') and first_screw in op.get('label','')
                                if capture:
                                    center=Mat(op['target']).Pos();eye_pos=[center[0]+240,center[1]-230,center[2]+230]
                                    r.setViewPose(invH(point_Zaxis_2_pose(eye_pos,[eye_pos[i]-center[i] for i in range(3)],[0,0,1])))
                                for index,u in enumerate(np.linspace(0,1,count)):
                                    if op.get('time_profile'):q,path_fraction=joint_at(op,u)
                                    else:q=interpolate_samples(qs,float(u),tangents);path_fraction=10*u**3-15*u**4+6*u**5
                                    delta=float(max(abs(np.array(q)-previous)));previous=q
                                    if kind=='motion':max_frame_delta=max(max_frame_delta,delta)
                                    else:max_conveyor_delta=max(max_conveyor_delta,delta)
                                    axis.setJoints(q)
                                    if op.get('spindle_turns'):spindle.setPose(spindle_origin*rotz(2*math.pi*op['spindle_turns']*path_fraction))
                                    if capture and index in [0,count//2,count-1]:
                                        r.Update();r.Command('Snapshot',str(folder/'evidence'/('first_screw_'+{0:'before',count//2:'middle',count-1:'after'}[index]+'.png')))
                                    delay=started+u*wall_duration-time.perf_counter()
                                    if delay>0:time.sleep(min(delay,.1))
                                if capture:r.setViewPose(overview)
                                entry['execution_backend']='NUMERICAL_IK_JOINT_PLAYBACK' if kind=='motion' else 'CONVEYOR_JOINT_PLAYBACK'
                            r.Update()
                            if kind=='motion':
                                actual=axis.PoseAbs()*axis.SolveFK(axis.Joints())*axis.PoseTool();err=pose_error(actual,Mat(op['target']))
                                entry.update(position_error_mm=err[0],orientation_error_deg=err[1])
                                if err[0]>1 or err[1]>1:
                                    save(folder/'failed_motion.json',{'operation':entry,'actual_tcp':actual.rows,'requested_tcp':op['target'],'joints':axis.Joints().list(),'expected_joints':op['qs'][-1],'tool':axis.PoseTool().rows,'reference':axis.PoseFrame().rows,'collisions':[[a.Name(),bb.Name(),i,j] for a,bb,i,j in r.CollisionPairs()] if r.Collisions() else []})
                                    raise RuntimeError('实际动画端点超差 '+str(err))
                            for item,holding in attached.items():
                                rb=robots[holding['robot']];expected=rb.PoseAbs()*rb.SolveFK(rb.Joints())*rb.PoseTool()*Mat(holding['held'])
                                if op.get('spindle_turns'):
                                    # Full turns return to the same stored relation.
                                    pass
                                if max(pose_error(expected,items[item].PoseAbs()))>.05:raise RuntimeError('工件未随工具运动 '+item)
                            if op.get('spindle_turns'):spindle.setPose(spindle_origin)
                        elif kind=='concept_tool':
                            if op['tool'] is not None:
                                spindle=exchange.select(op['tool']);spindle_origin=spindle.Pose()
                            else:
                                exchange.select();spindle=r.Item('Screwdriver_Axis');spindle_origin=spindle.Pose()
                            items={x.Name():x for x in r.ItemList()};nr['RA3']=NumericalRobot(robots['RA3'])
                            for contact in contact_config:
                                a,bb=contact['objects'];i,j=contact['links']
                                if contact['task']==contact_task and a in items and bb in items:r.setCollisionActivePair(0,items[a],items[bb],i,j)
                            time.sleep(sec/rate)
                        elif kind=='tool':
                            driver_adapter(r,op.get('mount_adapter'))
                            driver_extension(r,op.get('extension_mm',0),float(op['mode'][1:]));items={x.Name():x for x in r.ItemList()};nr['RA3']=NumericalRobot(robots['RA3'])
                            for contact in contact_config:
                                a,bb=contact['objects'];i,j=contact['links']
                                if contact['task']==contact_task and a in items and bb in items:r.setCollisionActivePair(0,items[a],items[bb],i,j)
                            previous_mode=str(r.getParam('Demo_Bit_Mode') or 'H3')
                            if previous_mode=='H2.5' and op['mode']!='H2.5':items['H3_Central_Shaft_CONCEPT'].Scale([3/2.5,3/2.5,1])
                            if previous_mode!='H2.5' and op['mode']=='H2.5':items['H3_Central_Shaft_CONCEPT'].Scale([2.5/3,2.5/3,1])
                            items['H5_Telescopic_Sleeve_CONCEPT'].setJoints([0]);items['H4_Telescopic_Sleeve_CONCEPT'].setJoints([op['h4']]);items['H5_Telescopic_Sleeve_CONCEPT'].setJoints([op['h5']])
                            r.setParam('Bit_Mode_State','MODE_'+op['mode']);r.setParam('Demo_Bit_Mode',op['mode']);time.sleep(sec/rate)
                        elif kind=='attach':
                            obj=items[op['item']];r.Update();old=obj.PoseAbs();old_parent=obj.Parent().Name()
                            expected_error=pose_error(old,Mat(op['expected_world']))
                            if expected_error[0]>1 or expected_error[1]>1:raise RuntimeError('附着前世界位姿与缓存不一致 '+op['item']+' '+str(expected_error))
                            obj.setParentStatic(items[op['parent']]);r.Update()
                            if max(pose_error(old,obj.PoseAbs()))>.01:raise RuntimeError('Attachment改变了世界位姿')
                            attached[op['item']]=op;entry['parent_before_after']=[old_parent,obj.Parent().Name()]
                            time.sleep(sec/rate)
                        elif kind=='release':
                            obj=items[op['item']];err=pose_error(obj.PoseAbs(),Mat(op['final']))
                            if err[0]>1 or err[1]>1:raise RuntimeError('释放前位姿误差超限 '+str(err))
                            obj.setParentStatic(items[op['parent']]);obj.setPoseAbs(Mat(op['final']));attached.pop(op['item'],None)
                            entry.update(small_alignment_mm=err[0],small_alignment_deg=err[1],parent_after=obj.Parent().Name());time.sleep(sec/rate)
                        elif kind=='screw_complete':
                            if op['item'] in installed:raise RuntimeError('螺钉重复计数')
                            installed.add(op['item']);inventory-=1
                            print(f'紧固演示 {len(installed)}/32 | 剩余库存 {inventory}',flush=True)
                        elif kind=='clamp_complete':clamps.add(op['clamp_id'])
                        elif kind=='fixture_clamp':
                            from .fixture_clamp import execute as fixture_execute
                            def check_local_tip():
                                r.Update()
                                if r.Collisions():raise RuntimeError('夹具驱动头局部动画出现非预期碰撞')
                            entry['internal_phases']=fixture_execute(r,op,rate,check_local_tip)
                            entry['execution_backend']='FIXTURE_TIP_ONLY_SIMULATION'
                            entry['RA3_path_status']='NOT_VERIFIED_OBSTRUCTED'
                            items={x.Name():x for x in r.ItemList()}
                        elif kind in ['fixture_index','fixture_motion']:
                            if kind=='fixture_motion':positioner.prepare();items={x.Name():x for x in r.ItemList()}
                            r.Update()
                            for part in op.get('fixed_supports',[]):
                                obj=items[part];parent=items[op['frame']].Parent()
                                if obj.Parent().item!=parent.item:obj.setParentStatic(parent)
                            poses=op['poses'];count=max(len(poses),math.ceil(sec/rate*25)+1);wall_duration=max(sec/rate,(count-1)/25)
                            for u in np.linspace(0,1,count):
                                blend=10*u**3-15*u**4+6*u**5
                                pose=interp_pose(Mat(poses[0]),Mat(poses[-1]),float(blend))
                                if kind=='fixture_motion':positioner.set(pose)
                                else:items[op['frame']].setPoseAbs(pose)
                                delay=started+u*wall_duration-time.perf_counter()
                                if delay>0:time.sleep(min(delay,.1))
                        elif kind=='product_group':
                            frame=r.Item(op['name'])
                            if not frame.Valid():frame=r.AddFrame(op['name'],r.ItemList(ITEM_TYPE_STATION)[0])
                            frame.setPoseAbs(Mat(op['pose']));frame.setVisible(False);r.Update();items[op['name']]=frame
                            old_poses={member:items[member].PoseAbs() for member in op['members']}
                            for member in op['members']:items[member].setParentStatic(frame)
                            r.Update()
                            if any(max(pose_error(old_poses[member],items[member].PoseAbs()))>.01 for member in op['members']):raise RuntimeError('成品分组改变了组件世界位姿')
                        else:time.sleep(sec/rate)
                        if kind in ['motion','axis','fixture_motion','fixture_index']:
                            r.Update();count=r.Collisions();entry['endpoint_collision_count']=count
                            if count:raise RuntimeError('动画执行后出现非预期碰撞 '+str([[a.Name(),bb.Name(),i,j] for a,bb,i,j in r.CollisionPairs()]))
                        entry.update(status='DEMO_EXECUTED',animation_wall_s=time.perf_counter()-started);log.append(entry);local+=sec
                        csv_write(folder/'animation_timeline.csv',log)
                        save(folder/'runtime_state.json',{'installed':sorted(installed),'held':list(attached),'inventory_remaining':inventory,'clamps_completed':sorted(clamps),'PHYSICAL_VALIDATION_STATUS':'NOT_VALIDATED'})
                    if action.get('placement'):placements.add(action['placement'])
                    completed_tasks.append(contact_task)
                    r.Command('Snapshot',str(folder/'evidence'/f'{len(completed_tasks):02}_{name}.png'))
                if not partial and (len(installed)!=32 or inventory!=0 or len(placements)!=9 or len(clamps)!=4):raise RuntimeError('完整产品动画计数未满足')
                if not partial:
                    product=r.Item('Demo_Finished_Product');finals={row['name']:Mat(row['pose']) for row in c.read('Final_CAD_Poses.json')};checks=[]
                    for member in sorted(placements):
                        expected=product.PoseAbs()*finals[member];actual=items[member].PoseAbs();mm,deg=pose_error(expected,actual)
                        checks.append({'item':member,'kind':'component','position_error_mm':mm,'orientation_error_deg':deg,'expected_world':expected.rows,'actual_world':actual.rows})
                    for screw in c.read('External_Screw_Inventory.json'):
                        expected=product.PoseAbs()*finals[screw['group']]*Mat(screw['native_transform']);actual=items[screw['rdk_name']].PoseAbs();mm,deg=pose_error(expected,actual)
                        checks.append({'item':screw['rdk_name'],'kind':'external_screw','position_error_mm':mm,'orientation_error_deg':deg,'expected_world':expected.rows,'actual_world':actual.rows})
                    csv_write(folder/'final_product_pose_checks.csv',checks)
                    if any(row['position_error_mm']>1 or row['orientation_error_deg']>1 for row in checks):raise RuntimeError('成品出料后的组件/螺钉相对CAD位姿超差')
                    center=product.PoseAbs().Pos();center[2]+=90
                    camera=[center[0]+500,center[1]-600,center[2]+450]
                    r.setViewPose(invH(point_Zaxis_2_pose(camera,[camera[i]-center[i] for i in range(3)],[0,0,1])))
                    r.Update();r.Command('Snapshot',str(folder/'evidence/99_finished_product.png'));r.setViewPose(overview)
                r.Save(str(DEMO/('Assembly_Demo_v2_900s_Output_Diagnostic.rdk' if preload_assembled else 'Assembly_Demo_v2_900s_M1_Partial.rdk' if partial else 'Assembly_Demo_v2_900s_Completed.rdk')))
                status='OUTPUT_ONLY_COMPLETED' if preload_assembled else 'PARTIAL_DEMO_COMPLETED' if partial else 'ANIMATION_READY'
            reset=b.reset();reset['differences']=compare_snapshots(before,reset['snapshot']);reset_ok=not reset['differences']
            save(folder/'reset_result.json',reset)
            save(folder/'reset_inventory.json',{'restored_external_stock':32 if reset_ok else None,'snapshot_differences':reset['differences'],'no_added_external_NEZI_stock':True})
            if not reset_ok:raise RuntimeError('动画后Reset失败')
        except Exception as ex:
            status='BLOCKED';error=str(ex)
            (folder/'error_traceback.txt').write_text(traceback.format_exc(),encoding='utf-8')
            try:
                if b.link:save(folder/'error_reset.json',b.reset())
            except Exception as reset_error:save(folder/'reset_error.json',{'error':str(reset_error)})
            raise
        finally:
            report={'status':status,'error':error,'policy':policy_label,'policy_source':result.get('policy_source'),'modeled_assembly_time_s':result.get('modeled_makespan_s'),
                'animation_wall_time_s':time.perf_counter()-wall,'training_wall_time_s':0,'preloaded_assembled_prefix':preload_assembled,'screws_completed':len(installed),'inventory_remaining':inventory,
                'placements_completed':len(placements),'clamps_completed':len(clamps),'evidence_level':'ASSEMBLY_DEMO / MODEL_ESTIMATED','PHYSICAL_VALIDATION_STATUS':'NOT_VALIDATED','result_folder':str(folder),'max_display_joint_step_deg':max_frame_delta if 'max_frame_delta' in locals() else None,'max_conveyor_display_step_mm':max_conveyor_delta if 'max_conveyor_delta' in locals() else None,'trajectory_hash':cache.get('trajectory_hash'),'reset_passed':reset_ok if 'reset_ok' in locals() else False}
            save(folder/'animation_result.json',report);csv_write(folder/'animation_timeline.csv',log)
            if not preload_assembled:
                save(DEMO/'data/animation_readiness.json',report);save(DEMO/'latest_animation.json',{'folder':str(folder)})
            else:save(DEMO/'latest_output_diagnostic.json',{'folder':str(folder)})
            b.disconnect()
    return report

def partial_m1():
    cache=read(DEMO/'data/trajectory_cache.json');names=['BASE','M1','M1_FASTEN'];time_s=0;events=[]
    for name,aid in zip(names,[0,1,9]):
        sec=cache['actions'][name]['duration_s'];events.append({'action_id':aid,'start_process_s':time_s,'end_process_s':time_s+sec});time_s+=sec
    return play(ROOT,events,{'modeled_makespan_s':time_s},5,'M1局部',True)

def output_diagnostic():
    cache=read(DEMO/'data/trajectory_cache.json');elapsed=0.;events=[]
    for name,aid in [('OUTPUT_LOAD',20),('OUTPUT_CONVEY',21)]:
        seconds=cache['actions'][name]['duration_s'];events.append({'action_id':aid,'start_process_s':elapsed,'end_process_s':elapsed+seconds});elapsed+=seconds
    return play(ROOT,events,{'modeled_makespan_s':elapsed},10,'OUTPUT_ONLY_DIAGNOSTIC',preload_assembled=True)

if __name__=='__main__':print(json.dumps(partial_m1(),ensure_ascii=False))
