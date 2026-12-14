"""End-to-end CLI acceptance, all outputs retained inside the RL project."""
from pathlib import Path
import csv
import json
import os
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
PYTHON = ROOT / '.venv/Scripts/python.exe'
LOGS = ROOT / 'reports/cli_acceptance'
LOGS.mkdir(parents=True, exist_ok=True)
ENV = dict(os.environ, PYTHONUTF8='1', PYTHONDONTWRITEBYTECODE='1', RL_NO_PAUSE='1')
CHECKS = []


def run(name, args, expected=0, input_text=None, command=None, timeout=120):
    started = time.perf_counter()
    proc = subprocess.run(command or [str(PYTHON), '-u', str(ROOT / 'main.py'), *args],
                          cwd=ROOT / 'reports', env=ENV, input=input_text,
                          capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=timeout)
    (LOGS / (name + '.log')).write_text(proc.stdout + '\nSTDERR\n' + proc.stderr, encoding='utf-8')
    row = {'name': name, 'returncode': proc.returncode, 'expected': expected, 'pass': proc.returncode == expected,
           'wall_s': time.perf_counter() - started, 'log': str(LOGS / (name + '.log'))}
    CHECKS.append(row)
    print(json.dumps(row, ensure_ascii=False), flush=True)
    if not row['pass']:
        raise RuntimeError(f'{name} failed: {proc.stderr[-2000:]}')
    return proc


def main():
    dqn = 'masked_dqn_20261114T174929_c39d1d'
    ppo = 'maskable_ppo_20261114T174942_c77455'
    run('doctor_from_other_cwd', ['doctor'])
    run('assembly_baseline_gate', ['baseline', '--backend', 'model', '--scenario', 'assembly_v1'], expected=2)
    run('assembly_provisional_cannot_bypass', ['train', '--algo', 'dqn', '--scenario', 'assembly_v1', '--allow-provisional-model', '--minutes', '.01'], expected=2)
    run('menu', ['menu'], input_text='0\n')
    run('launcher', [], command=['cmd.exe', '/d', '/c', str(ROOT / '_Run.cmd'), 'doctor'])
    for algo, run_id in [('dqn', dqn), ('ppo', ppo)]:
        before = json.loads(next((ROOT / 'runs').glob(f'**/{run_id}/run.json')).read_text(encoding='utf-8'))
        run(f'{algo}_wall_budget_resume', ['resume', '--run-id', run_id, '--minutes', '.1'])
        meta_file = next((ROOT / 'runs').glob(f'**/{run_id}/run.json'))
        after = json.loads(meta_file.read_text(encoding='utf-8'))
        assert after['global_steps'] > before['global_steps']
        assert after['cumulative_train_wall_s'] > before['cumulative_train_wall_s']
        assert after['last_session']['stop_reason'] == 'wall_budget'
        assert after['last_session']['session_wall_s'] >= 6
        run(f'{algo}_final_evaluation', ['evaluate', '--run-id', run_id, '--split', 'test', '--checkpoint', 'best'])
        run(f'{algo}_report', ['report', '--experiment', run_id])
        run(f'{algo}_toy_replay_rejected', ['replay', '--run-id', run_id, '--backend', 'robodk'], expected=2)
    run('source_final_integrity', ['audit'])
    result = {'passed': all(r['pass'] for r in CHECKS), 'evidence_level': 'SOFTWARE_TEST',
              'scope': 'CLI, wall-budget, persistence, cross-CWD paths, safe production/replay rejection', 'checks': CHECKS}
    (ROOT / 'reports/CLI_Acceptance.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    print('CLI ACCEPTANCE PASS', flush=True)


if __name__ == '__main__':
    main()
