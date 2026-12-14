"""Publish the current step records only after motion and saved-state checks."""
from repair_common import ROOT, read
import ast, json, runpy, hashlib

motion = read('Finished_Product_With_Screws_Transfer.json')
saved = read('Latest_Saved_Reset_Verification.json')
assert motion['status'] == 'TRANSPORT_WITH_26_SCREWS_PASS_CONDITIONAL_INTERNAL_FIT_AND_PAYLOAD_UNVERIFIED'
assert motion['external_screw_count'] == 26 and len(motion['motions']) == 7
assert motion['reset_contacts'] == []
assert saved['collisions_after_save_and_map_restore'] == []
assert saved['boundary_fail'] == [] and saved['restored_objects_checked'] == 35

launcher = ROOT / 'Validate_03_FR5_Product_External_Path_Offline.cmd'
text = launcher.read_text(encoding='utf8')
text = text.replace('validate_finished_upright_transfer.py', 'validate_finished_with_screws_transfer.py')
text = text.replace('Finished_Product_Upright_Transfer.json', 'Finished_Product_With_Screws_Transfer.json')
text = text.replace('nine CAD groups only', 'nine main CAD groups and 26 native screw instances')
launcher.write_text(text, encoding='utf8')

readme = ROOT / 'README.md'
text = readme.read_text(encoding='utf8').replace(
    '九个主组件以现有最终 CAD 位姿进行外部转运验证；不执行完整装配，不等于全部螺钉紧固后的完整成品验收。',
    '九个主组件和 26 颗原有连接螺钉以原生最终 CAD 位姿进行保持朝向的外部转运验证；不执行完整装配或逐颗旋入，不等于紧固、内部配合与负载验收。')
readme.write_text(text, encoding='utf8')

limitations = ROOT / 'Known_Limitations_CN.md'
text = limitations.read_text(encoding='utf8')
marker = '\n## 本次分段验证结果（2026-11-14）\n'
if marker in text:
    text = text.split(marker)[0]
text += marker + '''
图中 RA1 黑色夹爪已与法兰连接，随动和开合通过；FR5 保持右侧。
右侧输送带 0–130 mm、底盘上台，以及现有成品 CAD（九个主组件加 26 颗连接螺钉）的保持朝向转运、放置、释放和返回已完成离线几何检查。
主工程已复位，35 个对象恢复原供料/螺钉库存位姿，保存后重新恢复碰撞图并确认静态接触为 0、静态边界异常为 0。
这不解除上述未完成范围：成品内部配合接触、夹持力、总质量/重心、实际紧固和完整装配循环仍未验收。最初带件大幅换姿的路线仅保留作历史对照。
重新打开主工程后运行 Restore_Collision_Map_Offline.cmd；复测入口每次只运行一个。
'''
limitations.write_text(text, encoding='utf8')

for path in (ROOT / 'scripts').glob('*.py'):
    ast.parse(path.read_text(encoding='utf8'), filename=str(path))
runpy.run_path(str(ROOT / 'scripts/write_current_repair_report.py'), run_name='__main__')
outputs = [
    'Group14_3Robot_Repaired.rdk', 'Integration_Repair_Report_CN.md',
    'data/FR5_Base_Transfer_Completed.rdk',
    'data/FR5_Finished_With_Screws_Transfer_Completed.rdk',
    'data/Finished_Product_With_Screws_Transfer.json',
    'data/Latest_Saved_Reset_Verification.json',
    'evidence/05_RA1_Gripper_Connected.png',
    'evidence/07_Final_Reset_Live_Window.png',
    'evidence/FR5_Finished_With_Screws_Transfer_Completed.png',
]
manifest = []
for relative in outputs:
    path = ROOT / relative
    assert path.exists(), path
    manifest.append({'path':str(path), 'bytes':path.stat().st_size,
                     'sha256':hashlib.sha256(path.read_bytes()).hexdigest()})
(ROOT / 'data/Current_Step_Output_Files.json').write_text(
    json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf8')
print('CURRENT_STEP_DELIVERY_FINALIZED', len(manifest))
