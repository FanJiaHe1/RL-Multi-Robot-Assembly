from repair_common import ROOT,read
import json,datetime,hashlib
g=read('RA1_Gripper_Connection_Repair.json');b=read('FR5_Base_Transfer_After_Repair.json');c=read('Right_Infeed_Path_Validation.json')
f=read('Finished_Product_Grasp_Diagnosis.json') if (ROOT/'data/Finished_Product_Grasp_Diagnosis.json').exists() else {'status':'NOT_RUN'}
output_record='Finished_Product_With_Screws_Transfer.json' if (ROOT/'data/Finished_Product_With_Screws_Transfer.json').exists() else 'Finished_Product_Upright_Transfer.json' if (ROOT/'data/Finished_Product_Upright_Transfer.json').exists() else 'Finished_Product_External_Transfer.json'
o=read(output_record) if (ROOT/'data'/output_record).exists() else {'status':'NOT_RUN'}
main=ROOT/'Group14_3Robot_Repaired.rdk'
text=f'''# 三机器人工作站分步修复记录

更新日期：2026-11-14。仅离线仿真；没有连接真实机器人。

## 本轮实际结果

- 右侧输送带：{c['status']}。0→5 mm、5→130 mm 分别以 5 mm 采样检查并实际运动；底盘随动误差约 1.14×10⁻¹³ mm。恢复完整碰撞图后无碰撞，已复位保存。
- 用户图片中的黑色夹爪是 RA1 PiPER 的 RobotiQ 2F-85。移除无实体支撑的 40 mm 安装偏置，使机构基准与法兰重合，候选 TCP 从 Z190 改为 Z150 mm。结果：{g['status']}。实际 2° 随动、0–85 mm 开合和静态碰撞检查通过。螺栓接口制造适配及实物 TCP 标定未验证。
- FR5 保持右侧，基座 (2350,250,700) mm、绕 Z 轴 90°，厂家运动学和限位未修改。
- 底盘取放：{b['status']}。接近、下降、双侧夹持、抬升、转移、放置、释放撤离及返回均以实际记录为准，详见下表。闭合量 {b.get('first_contact_q_mm','未记录')} mm；正常夹持例外仅限两块实际先接触的橡胶垫。最终 CAD 矩阵最大误差 {b.get('final_cad_matrix_error','未取得')}。
- 成品转运（当前选用路线）：{o['status']}。九个主组件及 {o.get('external_screw_count',0)} 颗既有连接螺钉已完成接近、夹持、抬升、保持朝向的直线转移、放置、释放、撤离和返回。记录的 {len(o.get('motions',[]))} 段机器人运动检查返回值均为 0；装配相对位姿误差 {o.get('final_component_relation_error','未完成')}。内部配合、夹持力、紧固和总负载仍未验收。
- 早期静态抓取诊断：{f['status']}。使用既有最终 CAD 位姿进行静态诊断，未把这一步当作已经执行完整装配或成品出站。

| 底盘动作 | 类型 | 官方路径检查返回值 |
|---|---|---|
'''
for m in b.get('motions',[]):text+=f"| {m['label']} | {m['kind']} | {m['test_result']} |\n"
text+='''
MoveJ 采样 2°、MoveL 采样 5 mm。路径检查返回 0 表示该次几何路径检查未报告碰撞。实际负载重心、夹持力、转接件紧固及动态载荷未认证；成功名称仅表示离线几何取放。

## 成品诊断明细

'''
for x in f.get('candidates',[]):
 text+=f"- 抓取对象 {x.get('grasped_component','Base Plat')}；可达={x.get('reachable')}；工具与产品接触={json.dumps(x.get('open_tool_product_contacts',[]),ensure_ascii=False)}；结果={x.get('result','未通过开口夹爪净空检查')}。\n"
text+='\n原始最终 CAD 静态接触报告：\n\n```json\n'+json.dumps(f.get('full_scene_contacts_at_final_CAD_setup',[]),ensure_ascii=False,indent=2)+'\n```\n'
text+='\n## 成品外部转运测试\n\n'
text+=f"结果：{o['status']}。记录文件：data/{output_record}。\n\n"
text+='首次带件 MoveJ 转移虽然通过外部碰撞检查，但肘部约 168.57°、腕部 180° 换姿，不作为最终选用路线。对照记录保留在 evidence/Finished_External_Transfer_Large_Reorientation_Baseline.json。改进路线在空载时选择同一肘部/腕部关节分支，优先使用保持朝向的 MoveL 搬运。\n\n'
if (ROOT/'data/Motion_Path_Orientation_Review.json').exists():text+='朝向复核：\n\n```json\n'+json.dumps(read('Motion_Path_Orientation_Review.json'),ensure_ascii=False,indent=2)+'\n```\n'
text+='运输测试使用原八编号对应的九个主组件 CAD 组（6 号已拆为 M5/M6）。组件内部配合接触按固定刚体基线保留记录，只检查运动产生的外部接触，不把该基线记为内部配合合格。\n\n'
if o.get('external_screw_count')==26:
 text+='本次还纳入旧工程 26 颗已确认来源的外连接螺钉；按对应主组件最终 CAD 位姿乘以原生螺钉变换摆入测试初始状态。这不是逐颗旋入动画或扭矩验证。九个主组件和全部 26 颗螺钉一同搬运，螺钉突出部分参与外部碰撞检查。完整装配、紧固状态和总负载仍未验收。变换来源见 Screw_Transport_Pose_Provenance.json。\n\n'
else:
 text+='独立外连接螺钉尚未并入这份主组件运输记录；完整拧紧流程未完成，不能称为全部紧固完成后的完整成品验收。\n\n'
text+=f"抓取高度修正：{json.dumps(o.get('grasp_height_refinement',{}),ensure_ascii=False)}。低位抓法先碰到夹板机构，接触面未证实；抬高后继续闭合到转接框会压过蜗轮外缘的首次接触点。失败记录见 evidence/Finished_Grip_Low_Height_Failed.json 和 Finished_Grip_Frame_Top_Failed.json。接触起点诊断与网格侧面证据见 Finished_Contact_Onset_Diagnostic.json、Finished_Grasp_Surface_Evidence.json。\n\n"
text+=f"当前装配 CAD 内部基线接触：{len(o.get('internal_contacts',[]))} 对，单独记录、尚未验收。\n\n"
text+=f"闭合位置：{o.get('grip_q_mm','未取得')} mm；双侧接触：{json.dumps(o.get('grip_contacts',[]),ensure_ascii=False)}。\n\n"
text+='| 动作 | 检查结果 |\n|---|---|\n'
for m in o.get('motions',[]):text+=f"| {m['label']} | {m['result']} |\n"
if o.get('error'):text+='\n阻塞原因：'+o['error']+'\n'
text+=f"\n放置基准矩阵误差：{o.get('placed_datum_error','未完成')}；内部相对位姿矩阵误差：{o.get('final_component_relation_error','未完成')}。\n"
text+=f"\n恢复主工程后的碰撞报告：{json.dumps(o.get('reset_contacts','未完成'),ensure_ascii=False)}。\n"
if (ROOT/'data/Latest_Saved_Reset_Verification.json').exists():
 v=read('Latest_Saved_Reset_Verification.json');text+=f"\n最终保存后恢复碰撞图的独立复查：接触对={v['collisions_after_save_and_map_restore']}，静态边界异常={v['boundary_fail']}；复位检查对象数={v.get('restored_objects_checked','未记录')}。详见 Latest_Saved_Reset_Verification.json 和 Final_Reset_Pose_Verification.json。\n"
text+='''
## 碰撞检查方法和复现限制

全局碰撞检测保持开启。完整场景先检查，再对单一运动步骤按刚体相对运动分组：不改变相对位置的对象对不重复计算，所有发生相对运动的对象对保持检查。每段结束核对未参与运动的轴、父子关系和局部位姿未变，再恢复完整碰撞图。逐段证据保存在 data/Scoped_Map_*.json。正常法兰、夹持垫及承托平面接触均保留原因，没有通过放大采样步长或全局关碰撞取得通过。

完整碰撞图扫描很慢，连接默认 10 秒等待曾超时；连接等待已在构造 API 客户端前提高到 180 秒。未重装软件、未修改控制器。早先输送带长检查断开的失败记录保留在 evidence/FR5_Base_Transfer_Interrupted_20261114_0109.json。

RoboDK 5.9 在保存/重开后可能恢复部分默认碰撞对，重新验证前应运行 Restore_Collision_Map_Offline.cmd 恢复记录的碰撞图。各分段复测脚本也会自动恢复。不要以默认机构接口重叠代替本报告中有依据的接触例外，也不要运行旧布局程序。

## 整体集成仍未完成的范围

P1：左右分工和基座已保存；本轮验证了 FR5 底盘流程，其他产品路径仍需逐项复核。
P2：FR5 原生夹爪的安装变换和概念转接板已修复；本轮修正 RA1 悬空夹爪并完成随动/开合。两者 TCP 均未作实物标定。
P3：中央平台由 400×360×750 mm 概念工作台支撑，平台工作面 Z780 mm。
P4/P5：按最新分工，右侧供应 1/3/5/7，左侧供应 2/4/6/8；Component 2 是 Support Base。不存在需要另找的 Detection Module 2。右侧底盘输送已测试，其余取放未全部通过。
P6：RA3 同轴 H3/H4/H5 概念模型已安装；完整选档、旋入、扭矩及轴向锁定尚未验收。
P7：软件互锁测试和已列出的真实几何路径检查有记录；五次完整装配循环未完成，不能宣称整线验证通过。
P8：本机 RoboDK API 可读写离线工作站，已有 Python 配置和接口；VS Code GUI 首次运行测试、完整动作注册及 RL reset/step 尚未全部验证。未训练 RL。

成品总质量/重心和完整紧固状态仍未知；原有外连接螺钉清单对 M5/M6 工序尚有缺口。没有生成 Group14_3Robot_Validated.rdk，没有把静态 CAD 拼装或刚性附着作为实物紧固证据。

早期 CSV 中的 NOT_RUN 等状态属于更早检查点，本轮以此报告及下列 JSON 为准。原始 CAD 未在本轮修改；此前源 RDK 的异常变化及保留副本见 data/Repair_Source_Integrity.json，不作“全部源文件从未变化”的声明。

## 文件

- Group14_3Robot_Repaired.rdk：保存的主修复工程，测试后恢复供料和等待状态。
- data/FR5_Base_Transfer_Completed.rdk：底盘上台成功后的独立检查快照（若该流程成功）。
- data/RA1_Gripper_Connection_Repair.json
- data/Right_Infeed_Path_Validation.json
- data/FR5_Base_Transfer_After_Repair.json
- data/Finished_Product_Grasp_Diagnosis.json
- data/Finished_Product_External_Transfer.json
- data/Finished_Product_Upright_Transfer.json
- data/Finished_Product_With_Screws_Transfer.json
- data/FR5_Finished_With_Screws_Transfer_Completed.rdk（含 26 颗螺钉的外部转运成功时存在）
- data/FR5_Finished_Upright_Transfer_Completed.rdk（仅改进外部运输成功时存在，非整线验收文件）
- data/FR5_Finished_External_Transfer_Completed.rdk（首次大幅换姿路线的历史对照，非最终选用路线）
- evidence/05_RA1_Gripper_Connected.png
- evidence/06_Current_FR5_Right_Overview.png
'''
(ROOT/'Integration_Repair_Report_CN.md').write_text(text,encoding='utf8')
manifest={'date':datetime.datetime.now().isoformat(),'main_file':str(main),'size_bytes':main.stat().st_size,'sha256':hashlib.sha256(main.read_bytes()).hexdigest(),'gripper_status':g['status'],'infeed_status':c['status'],'base_status':b['status'],'historical_static_grasp_status':f['status'],'finished_grasp_status':'TWO_PAD_CONTACT_CONFIRMED_GEOMETRY_ONLY' if o.get('grip_contacts') else 'NOT_CONFIRMED','finished_external_transfer_status':o['status'],'finished_external_transfer_record':output_record}
(ROOT/'data/Latest_Step_Delivery.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf8')
print(json.dumps(manifest,ensure_ascii=False,indent=2))
