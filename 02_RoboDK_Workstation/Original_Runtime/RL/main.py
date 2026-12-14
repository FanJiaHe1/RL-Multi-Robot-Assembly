"""Project-root-based CLI. Algorithms, state and RoboDK stay in their modules."""
from pathlib import Path
import argparse
import json
import os
import sys
import traceback

ROOT = Path(__file__).resolve().parent
os.environ.setdefault('PYTHONUTF8', '1')
os.environ.setdefault('MPLCONFIGDIR', str(ROOT / '.cache/matplotlib'))
os.environ.setdefault('TORCH_HOME', str(ROOT / '.cache/torch'))
sys.dont_write_bytecode = True
for stream in (sys.stdout, sys.stderr):
    if hasattr(stream, 'reconfigure'):
        stream.reconfigure(encoding='utf-8', errors='replace')


def parser():
    p = argparse.ArgumentParser(description='三机器人中央 RL 调度 V1（仅离线）')
    sub = p.add_subparsers(dest='command', required=True)
    sub.add_parser('doctor')
    sub.add_parser('audit')
    sub.add_parser('assembly-audit')
    v = sub.add_parser('validate')
    v.add_argument('--scope', choices=['reset', 'software', 'interfaces', 'action'], default='reset')
    v.add_argument('--action-id', type=int)
    b = sub.add_parser('baseline')
    b.add_argument('--backend', choices=['model', 'robodk'], default='model')
    b.add_argument('--scenario', default='assembly_v1')
    b.add_argument('--allow-provisional-model', action='store_true')
    t = sub.add_parser('train')
    t.add_argument('--algo', choices=['dqn', 'ppo'], required=True)
    t.add_argument('--backend', choices=['model'], default='model')
    t.add_argument('--scenario', default='assembly_v1')
    t.add_argument('--minutes', type=float, default=20)
    t.add_argument('--seed', type=int, default=7)
    t.add_argument('--max-steps', type=int)
    t.add_argument('--allow-provisional-model', action='store_true')
    r = sub.add_parser('resume')
    r.add_argument('--run-id')
    r.add_argument('--minutes', type=float)
    r.add_argument('--max-steps', type=int)
    e = sub.add_parser('evaluate')
    e.add_argument('--run-id')
    e.add_argument('--split', choices=['validation', 'test'], default='test')
    e.add_argument('--checkpoint', choices=['best', 'latest'], default='best')
    replay = sub.add_parser('replay')
    replay.add_argument('--run-id')
    replay.add_argument('--backend', choices=['robodk'], default='robodk')
    replay.add_argument('--scope', choices=['right_infeed_130', 'base_transfer'])
    report = sub.add_parser('report')
    report.add_argument('--experiment', required=True)
    results = sub.add_parser('results')
    results.add_argument('--open', action='store_true', dest='open_folder')
    sub.add_parser('assembly')
    sub.add_parser('menu')
    night=sub.add_parser('overnight')
    night.add_argument('--scenario',choices=['assembly_demo_v2_900s'],default='assembly_demo_v2_900s')
    night.add_argument('--hours',type=float,default=10)
    night.add_argument('--action',choices=['start','status','stop'],default='start')
    d = sub.add_parser('demo')
    d.add_argument('demo_action', choices=['prepare','play','train','compare'])
    d.add_argument('--algo', choices=['dqn','ppo'], default='dqn')
    d.add_argument('--minutes', type=float)
    d.add_argument('--max-steps', type=int)
    d.add_argument('--run-id')
    d.add_argument('--policy', choices=['baseline_fixed','baseline_ready_priority','dqn','ppo'], default='baseline_fixed')
    d.add_argument('--rate', type=float, default=5)
    d.add_argument('--interactive', action='store_true')
    return p


def dispatch(args):
    if args.command=='overnight':
        from overnight_runner import launch,status,request_stop,show_status
        if args.action=='start':
            result=launch(args.hours);print(f"已启动独立夜间任务，计划训练 {args.hours:g} 小时。");show_status();return None
        if args.action=='status':show_status();return None
        result=request_stop();print(result['message']);print('结果目录：'+result['result_folder']);return None
    if args.command == 'demo':
        from src.demo.cli import dispatch as demo_dispatch
        return demo_dispatch(ROOT,args)
    if args.command == 'doctor':
        from src.audit.readiness import doctor
        return doctor(ROOT)
    if args.command == 'audit':
        from src.audit.readiness import audit
        return audit(ROOT, verify_source=True)
    if args.command == 'assembly-audit':
        from src.assembly.integration import audit_bindings, recorded_check
        return recorded_check(ROOT, '23 动作登记审计', lambda: audit_bindings(ROOT))
    if args.command == 'validate':
        from src.assembly.integration import recorded_check, validate_action, validate_interfaces
        if args.scope == 'interfaces':
            return validate_interfaces(ROOT)
        if args.scope == 'action':
            if args.action_id is None:
                raise ValueError('validate --scope action requires --action-id')
            return recorded_check(ROOT, f'动作 {args.action_id} 局部接口', lambda: validate_action(ROOT, args.action_id))
        if args.scope == 'software':
            import subprocess
            result = subprocess.run([sys.executable, '-m', 'pytest', str(ROOT / 'tests'), '-q'], cwd=ROOT)
            return {'passed': result.returncode == 0, 'evidence_level': 'SOFTWARE_TEST', 'scope': 'automated tests', 'returncode': result.returncode}
        from src.backends.robodk_backend import RoboDKExecutionBackend
        from src.audit.readiness import audit
        result = recorded_check(ROOT, '完整初始状态 Reset 五次', lambda: RoboDKExecutionBackend(ROOT).validate_reset(repetitions=5))
        audit(ROOT)
        return result
    if args.command == 'baseline':
        if args.backend == 'robodk':
            if args.scenario != 'assembly_v1':
                raise ValueError('RoboDK baseline only supports the real assembly scenario')
            from src.assembly.integration import baseline_preflight, recorded_check
            return recorded_check(ROOT, '完整 Rule-Based 装配预检', lambda: baseline_preflight(ROOT))
        from src.training.evaluate import baseline
        return baseline(ROOT, scenario=args.scenario, allow_provisional_model=args.allow_provisional_model)
    if args.command == 'train':
        from src.training.train import train
        return train(ROOT, algo=args.algo, scenario=args.scenario, minutes=args.minutes, seed=args.seed,
                     allow_provisional_model=args.allow_provisional_model, max_steps=args.max_steps)
    if args.command == 'resume':
        from src.training.train import resume
        return resume(ROOT, args.run_id, minutes=15 if args.minutes is None else args.minutes, max_steps=args.max_steps)
    if args.command == 'evaluate':
        from src.training.evaluate import evaluate
        return evaluate(ROOT, args.run_id, split=args.split, checkpoint=args.checkpoint)
    if args.command == 'replay':
        from src.backends.robodk_backend import RoboDKExecutionBackend, DispatchRejected
        if args.run_id:
            from src.training.checkpointing import find_run
            run_dir = find_run(ROOT, args.run_id)
            meta = json.loads((run_dir / 'run.json').read_text(encoding='utf-8'))
            if meta.get('scenario') == 'software_test' or meta.get('evidence_level') == 'SOFTWARE_TEST':
                raise DispatchRejected('SOFTWARE_TEST 策略不映射到产线。使用 replay --scope base_transfer 单独复验真实局部动作。')
            raise DispatchRejected('完整策略回放被 G4/G6 阻止：当前尚无完整注册的装配宏动作链。')
        if not args.scope:
            raise ValueError('replay requires --run-id or explicit --scope')
        from src.assembly.integration import recorded_check
        return recorded_check(ROOT, 'RoboDK 局部回放 ' + args.scope, lambda: RoboDKExecutionBackend(ROOT).replay_scope(args.scope))
    if args.command == 'report':
        from src.audit.experiment_report import report_experiment
        return report_experiment(ROOT, args.experiment)
    if args.command == 'results':
        from src.reporting.session_results import open_results, results_directory
        directory = open_results(ROOT) if args.open_folder else results_directory(ROOT)
        print(f'训练结果位于 {directory}')
        return None
    if args.command == 'assembly':
        from src.audit.menu import training_minutes
        from src.audit.readiness import assembly_error
        from src.reporting.session_results import SessionResult
        error = assembly_error(ROOT)
        if error is not None:
            request = SessionResult(ROOT, scenario='assembly_v1')
            with request.recording():
                raise error
        print('装配模型通过运行检查。')
        choice = input('1. 训练 DQN  2. 训练 PPO  0. 返回 > ').strip()
        if choice in {'1', '2'}:
            command = ['train', '--algo', 'dqn' if choice == '1' else 'ppo',
                       '--scenario', 'assembly_v1', '--minutes', str(training_minutes())]
            return dispatch(parser().parse_args(command))
        return None
    if args.command == 'menu':
        from src.audit.menu import run_menu
        return run_menu(ROOT, execute)
    raise ValueError(args.command)


def execute(argv, interactive=False):
    args = parser().parse_args(argv)
    try:
        if args.command in {'resume', 'evaluate'} and args.run_id is None:
            from src.audit.menu import choose_run, training_minutes
            args.run_id = choose_run(ROOT)
            if args.run_id is None:
                return 0
            if args.command == 'resume' and args.minutes is None:
                args.minutes = training_minutes()
        result = dispatch(args)
        if isinstance(result, dict) and (result.get('passed') is False or result.get('status') in {'FAILED', 'BLOCKED', 'NOT_STARTED'}):
            print(json.dumps(result, ensure_ascii=False, indent=2, default=str))
            return 2
        if args.command == 'demo' and args.interactive and isinstance(result, dict):
            print('本次操作完成。结果目录：' + str(result.get('result_folder', '见上方记录')), flush=True)
            if result.get('run_id'):print('实验编号：' + result['run_id'], flush=True)
            if os.environ.get('RL_PAUSE_ON_ERROR') == '1':input('按回车关闭窗口。')
            return 0
        if result is not None and args.command not in {'train', 'resume', 'assembly'}:
            if interactive and args.command == 'baseline' and args.backend == 'robodk':
                print(f"完整规则装配：{result['status']}；完整产品模拟时间 NA。详见 {result['result_folder']}")
            elif interactive and args.command == 'assembly-audit':
                print(f"23 个动作：{result['partial_diagnostic_bindings']} 个局部接口，{result['complete_production_actions']} 个完整生产动作；完整时长缺失 {result['missing_complete_durations']} 项。")
            elif interactive and args.command == 'baseline':
                from src.audit.menu import show_baselines
                show_baselines(result)
            elif interactive and args.command == 'replay':
                print(f"{result['scope']} | {result['evidence_level']} | {result['status']}")
            elif not interactive:
                print(json.dumps(result, ensure_ascii=False, indent=2, default=str))
        if isinstance(result, dict) and (result.get('passed') is False or result.get('status') in {'FAILED', 'BLOCKED', 'NOT_STARTED'}):
            return 2
        return 0
    except (KeyboardInterrupt, EOFError):
        print('已停止当前操作。', file=sys.stderr)
        return 130
    except Exception as exc:
        from src.audit.readiness import ASSEMBLY_BLOCKERS, ASSEMBLY_CHECKLIST
        from src.core.task_graph import ReadinessError
        error_dir = ROOT / 'reports'
        error_dir.mkdir(exist_ok=True)
        diagnostic = error_dir / 'Last_CLI_Error.txt'
        diagnostic.write_text(traceback.format_exc(), encoding='utf-8')
        if hasattr(exc, 'result_folder'):
            diagnostic = exc.result_folder / '运行日志.txt'
        scenario = getattr(exc, 'result_scenario', getattr(args, 'scenario', None))
        if isinstance(exc, ReadinessError) and scenario == 'assembly_v1':
            print('真实装配暂不可训练。', file=sys.stderr)
            for reason in ASSEMBLY_BLOCKERS:
                print('  ' + reason, file=sys.stderr)
            print(f'待完成清单 {error_dir / ASSEMBLY_CHECKLIST}', file=sys.stderr)
        else:
            message = str(exc).splitlines()
            print(f'操作未完成。{message[0][:200] if message else type(exc).__name__}', file=sys.stderr)
        print(f'运行日志 {diagnostic}', file=sys.stderr)
        return 2


def main():
    return execute(sys.argv[1:])


if __name__ == '__main__':
    try:
        exit_code = main()
    except SystemExit as exc:
        exit_code = exc.code
    # The double-click menu owns its console. Its short-lived .cmd parent exits
    # before training, so Ctrl+C cannot leave a pending batch-abort prompt.
    if exit_code and os.environ.get('RL_PAUSE_ON_ERROR') == '1':
        try:
            input('操作未完成。请保留上方日志，按回车关闭窗口。')
        except (EOFError, KeyboardInterrupt):
            pass
    raise SystemExit(exit_code)
