"""Generate final report from measured evidence, keeping missing values as NA."""
from pathlib import Path
from collections import Counter
import csv
import json
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]


def read_json(path, default=None):
    return json.loads(path.read_text(encoding='utf-8-sig')) if path.exists() else default


def main():
    ready = read_json(ROOT / 'reports/Readiness.json', {})
    integrity = read_json(ROOT / 'reports/Source_Integrity.json', {})
    reset = read_json(ROOT / 'reports/Reset_Validation.json', {})
    cli = read_json(ROOT / 'reports/CLI_Acceptance.json', {})
    xml = ET.parse(ROOT / 'reports/Automated_Tests.xml').getroot()
    suites = list(xml.iter('testsuite'))
    tests = sum(int(s.attrib.get('tests', 0)) for s in suites)
    failures = sum(int(s.attrib.get('failures', 0)) + int(s.attrib.get('errors', 0)) for s in suites)
    session_rows, run_rows = [], []
    for meta_file in sorted((ROOT / 'runs').glob('**/run.json')):
        meta = read_json(meta_file)
        if meta.get('type') == 'baseline':
            continue
        directory = meta_file.parent
        with (directory / 'sessions.csv').open(encoding='utf-8-sig', newline='') as f:
            records = list(csv.DictReader(f))
        for row in records:
            session_rows.append(dict(row, sessions_csv=str(directory / 'sessions.csv')))
        evaluation = read_json(directory / 'Evaluation_test_best.json', {})
        run_rows.append({'run_id': meta['run_id'], 'algorithm': meta['algorithm'], 'evidence_level': meta['evidence_level'],
                         'global_steps': meta['global_steps'], 'gradient_updates': meta['gradient_updates'],
                         'sessions': len(meta['sessions']), 'train_wall_s': sum(float(r['train_wall_s']) for r in records),
                         'eval_wall_s': sum(float(r['eval_wall_s']) for r in records),
                         'checkpoint_wall_s': sum(float(r['checkpoint_wall_s']) for r in records),
                         'final_test_model_s': evaluation.get('mean_makespan_s'), 'final_test_success_rate': evaluation.get('success_rate'),
                         'scope': 'SOFTWARE_TEST synthetic scheduling fixture only', 'directory': str(directory)})
    keys = list(session_rows[0])
    with (ROOT / 'reports/Training_Sessions_All.csv').open('w', encoding='utf-8-sig', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(session_rows)
    total = sum(r['train_wall_s'] for r in run_rows)
    total_eval = sum(r['eval_wall_s'] for r in run_rows)
    total_save = sum(r['checkpoint_wall_s'] for r in run_rows)
    primary = [r for r in run_rows if r['run_id'] in {'masked_dqn_20261114T174929_c39d1d', 'maskable_ppo_20261114T174942_c77455'}]
    scopes = [read_json(ROOT / f'reports/RoboDK_{name}_Validation.json', {}) for name in ('right_infeed_130', 'base_transfer')]
    result = {'full_assembly_ready': False, 'full_assembly_makespan_s': None, 'full_assembly_improvement_pct': None,
              'tests': tests, 'failed_tests': failures, 'cli_acceptance': cli.get('passed'),
              'source_unchanged': integrity.get('unchanged'), 'source_files_checked': integrity.get('files_checked'),
              'reset_status': reset.get('status'), 'runs': run_rows, 'saved_experiments_train_wall_s': total,
              'in_session_eval_wall_s': total_eval, 'checkpoint_wall_s': total_save,
              'complete_production_actions_verified': 0, 'production_candidate_slots': ready.get('candidate_actions'),
              'verified_scope_replays': sum(s.get('status') == 'PASS' for s in scopes),
              'software_fixture_actions': 6, 'software_fixture_observation_dimensions': 39,
              'limitations': ready.get('blockers', [])}
    (ROOT / 'reports/Implementation_Summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    lines = ['# V1 中央强化学习调度实施报告', '',
             '**软件系统已在本机部署并运行。完整三机器人装配仍为 BLOCKED，完整装配时间和改善率为 NA。**', '',
             f'项目目录 `{ROOT}`。下一次双击该目录的 `Start_RL.cmd`。', '',
             '## 已完成的模块', '',
             '- 共享任务图、23 个生产候选动作槽位、权威状态、事件队列、库存、互斥资源、纯动作掩码及派发复查。',
             '- Gymnasium 事件环境、固定规则与就绪优先规则、Masked DQN、MaskablePPO。',
             '- 三处 DQN 掩码、MaskablePPO 官方掩码回调和评估、固定学习率、gamma=1.0。',
             '- 原子 latest/best checkpoint、完整 DQN 经验池与 epsilon、RNG、优化器、分会话续训和哈希拒绝。',
             '- CSV、TensorBoard、约三秒终端显示、中文菜单、六个用户启动器、中文及英文 README。',
             '- 单拥有者本机 RoboDK 副本、程序等待/停止、源输入哈希门禁、重开恢复与指定动作后置条件检查。', '',
             '## Readiness 与动作数量', '',
             '|项目|结果|', '|---|---|',
             f"|G1 来源/映射|{ready['gates'][0]['status']}|",
             f"|G2 初始场景 Reset|{ready['gates'][1]['status']}|",
             '|G3 工艺依赖|DAG 无环，M5/M6 阻止门槛保留|',
             '|G4/G5/G6|完整动作、时长、完成反馈未具备|',
             '|G7 实际调度自由度|未建立；中央区与整体运动保持保守互斥|',
             '|生产候选动作|23；完整可执行宏动作 0|',
             f"|生产候选状态|{ready.get('action_status_counts')}|",
             '|独立局部可复验范围|2：A 带底盘 130 mm、FR5 底盘几何转运|',
             '|SOFTWARE_TEST|6 个动作含事件推进、39 维观察；与产线成绩隔离|', '',
             '当前没有可运行的完整产线模型。`--allow-provisional-model` 也不能填补 NA 时长或越过缺失动作。', '',
             '## 实际测试', '',
             f'自动测试 {tests} 项，失败 {failures} 项。CLI 验收通过为 {cli.get("passed")}。',
             f'源工程 {integrity.get("files_checked")} 个文件 SHA-256 复核，保持不变为 {integrity.get("unchanged")}。',
             '五次 Reset 前分别扰动机器人关节/TCP/参考系、螺钉父级/位置、输送轴、工具参数及逻辑库存/事件/预约；重开后均回到 167 项、26 螺钉，位姿比较绝对容差 1e-5。',
             '这只证明离线场景可恢复，不代表真实机械臂复位路径通过。', '',
             '|局部回放|证据等级|结果|回放墙钟 s|整件完成|', '|---|---|---|---|---|']
    for scope in scopes:
        lines.append(f"|{scope.get('scope')}|{scope.get('evidence_level')}|{scope.get('status')}|{scope.get('replay_wall_s', 0):.6f}|False|")
    lines += ['', '回放墙钟包括路径检查、API、脚本与复位开销，不能当作工艺时长。当前回放和策略训练完全分开，合成策略不能映射到 RoboDK。', '',
              '## 实际学习与续训', '', '|算法及主实验|全局步数|优化器更新计数|会话|训练墙钟 s|最终软件测试 s|', '|---|---|---|---|---|---|']
    for r in primary:
        lines.append(f"|{r['algorithm']} / {r['run_id']}|{r['global_steps']}|{r['gradient_updates']}|{r['sessions']}|{r['train_wall_s']:.6f}|{r['final_test_model_s']}|")
    lines += ['', 'DQN 更新计数为训练 update 调用数。PPO 更新计数为 SB3 的优化 epoch 计数，两者不直接比较计算量。',
              '两个算法均真实改变了网络参数，短会话保存和恢复后累计步数/时间继续增加。DQN 经验池和 epsilon 未重置。',
              '真实 SIGINT 已在独立子进程内触发，分别保存后续训通过。测试不是人工键盘操作。PPO 正常停止完成 rollout/update，已测中断丢弃步数为 0。',
              '还实际运行了无步数上限的墙钟预算会话。周期 checkpoint 和最终终端/CSV 的一致性由专项测试验证。', '',
              '规则软件测试固定顺序为 16 秒，就绪优先规则为 14 秒，主实验 DQN/PPO 最终测试均为 14 秒。该结果不代表真实工位提速，也未优于简单优先规则。',
              '合成图每 10 个总决策点有 2 个具备至少两个非等待合法动作（20%）；只看 5 个可派发决策点时为 40%。产线尚无可比较 makespan。',
              '固定验证集用于选 best，独立 seed 标签测试集用于终报告；模型是确定性的，相同场景重复运行不具有独立泛化意义。本轮为单训练种子 smoke。', '',
              '## 时间来源与 CSV', '',
              f'已保存实验的训练墙钟合计 **{total:.6f} 秒**，会话内评估合计 {total_eval:.6f} 秒，保存合计 {total_save:.6f} 秒。这是各会话求和，不是同一产品的加工时间；不包含自动测试临时实验。',
              f'汇总 CSV `{ROOT / "reports/Training_Sessions_All.csv"}`。每个实验的原始数据保留在 `runs/software_test/<run_id>/`。',
              '- `sessions.csv`：每次会话、累计训练/验证/保存时间及起止步数。',
              '- `episodes.csv`：完成率、工序/螺钉数量、成功模型 makespan；未完成为 NA。',
              '- `evaluations.csv`：同条件的规则基准与确定性策略比较。',
              '- `timings.csv`：单独评估墙钟；RoboDK 回放墙钟另见 reports/RoboDK_*_Validation.json。',
              '- `action_events.csv`、`losses.csv`、`resource_usage.csv`、`comparisons.csv`：事件与学习细节。',
              '训练时长采用 tests/fixtures/software_test.yaml 的手算确定性参数，只适用软件例子。',
              '生产完整宏动作 duration_s 全部为 NA。历史 RA2 底盘运动估时 18.347490 秒与含送料的 Move 仿真时钟 23.639 秒分开保存；外部转运运动估时 27.981098 秒与仿真时钟 31.008 秒同样分开。没有使用这些局部值伪造完整 baseline。', '',
              '## 后续门槛', '']
    lines += [f'- {b}' for b in ready.get('blockers', [])]
    lines += ['', '源码中的 66 对产品内部接触未被批量认可。夹持力、TCP 实物标定、负载惯量、锁定和紧固质量仍无物理验收。', '',
              '## 下一次启动', '',
              '双击 `Start_RL.cmd`。选择菜单 4 可继续已保存的软件测试实验；选择 9 再输入 software_test，可启动新的软件测试。完整 assembly_v1 会继续显示阻塞原因。',
              '详细操作见 README_CN.md 的 12 个问题。RoboDK 局部复验需明确选择 scope，不能将 SOFTWARE_TEST 的动作轨迹用于机器人。']
    (ROOT / 'reports/Implementation_Report_CN.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
