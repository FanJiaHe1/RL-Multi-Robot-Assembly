"""Readable summaries generated from durable CSV, preserving evidence scope."""
import csv
import json
from statistics import mean, median, pstdev
from src.training.checkpointing import find_run


def report_experiment(root, run_id):
    directory = find_run(root, run_id)
    meta = json.loads((directory / 'run.json').read_text(encoding='utf-8'))
    if meta.get('type') == 'baseline':
        result = json.loads((directory / 'Baseline_Diagnostics.json').read_text(encoding='utf-8'))
        path = directory / 'Experiment_Report_CN.md'
        lines = ['# 规则基准软件诊断', '', f"等级 {result['evidence_level']}，场景 {result['scenario']}。", '',
                 '|策略|完成|模型时间 s|有效选择比例（含事件推进决策）|', '|---|---|---|---|']
        for kind, row in result['results'].items():
            lines.append(f"|{kind}|{row['success']}|{row['modeled_makespan_s']}|{row['meaningful_choice_ratio']}|")
        lines += ['', '该合成任务图仅用于软件验证。完整产线时间和改善率 NA。']
        path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
        return {'run_id': run_id, 'evidence_level': result['evidence_level'], 'report': str(path), 'production_improvement_pct': None}
    tables = {}
    for name in ('sessions', 'episodes', 'evaluations'):
        path = directory / f'{name}.csv'
        if not path.exists():
            path = directory / 'logs' / f'{name}.csv'
        with path.open(encoding='utf-8-sig', newline='') as f:
            tables[name] = list(csv.DictReader(f))
    episodes = tables['episodes']
    successful = [r for r in episodes if r.get('success', '').lower() in {'true', '1'}]
    values = [float(r['modeled_makespan_s']) for r in successful if r.get('modeled_makespan_s') not in {None, '', 'NA'}]
    total_train = sum(float(r.get('train_wall_s') or 0) for r in tables['sessions'])
    level = meta.get('evidence_level', 'NA')
    report = {'run_id': run_id, 'evidence_level': level, 'scope': meta.get('scenario', meta.get('scenario_id')),
              'sessions': len(tables['sessions']), 'episodes': len(episodes), 'successful_episodes': len(successful),
              'total_train_wall_s': total_train, 'successful_modeled_mean_s': mean(values) if values else None,
              'successful_modeled_median_s': median(values) if values else None,
              'successful_modeled_std_s': pstdev(values) if values else None,
              'full_assembly_improvement_pct': None,
              'limitation': '探索回合统计不与确定性基准混比，见 evaluations.csv 配对结果。SOFTWARE_TEST 不是产线成绩。'}
    path = directory / 'Experiment_Report_CN.md'
    path.write_text('# 实验汇总\n\n' + '\n\n'.join(f'{k}: {v if v is not None else "NA"}' for k, v in report.items()) + '\n', encoding='utf-8')
    return dict(report, report=str(path))
