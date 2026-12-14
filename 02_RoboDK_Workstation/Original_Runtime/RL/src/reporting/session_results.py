"""User-facing files for one training request. The runs directory stays authoritative."""
from contextlib import contextmanager, redirect_stderr, redirect_stdout
import csv
from datetime import datetime
import math
import os
from pathlib import Path
import sys
import tempfile
import traceback
from uuid import uuid4

from filelock import FileLock

from src.core.task_graph import ReadinessError
from src.reporting.csv_logger import cell


FIELDS = (
    "run_id session_id algorithm scenario evidence_level status started_at ended_at "
    "actual_training_started train_wall_s eval_wall_s save_wall_s cumulative_train_wall_s "
    "steps_added total_steps episodes_completed eval_success_rate baseline_makespan_s "
    "policy_makespan_s improvement_pct result_folder checkpoint_path"
).split()
EPISODE_FIELDS = "episode_id return success modeled_makespan_s tasks_completed tasks_required failure_reason".split()
EVALUATION_FIELDS = (
    "phase checkpoint_steps eval_seed scenario_id evidence_level scope success baseline_makespan_s "
    "policy_makespan_s improvement_pct task_graph_hash duration_model_hash config_hash"
).split()
STATUS_LABELS = {"completed": "完成", "interrupted": "用户中断并保存", "failed": "失败", "not_started": "未启动"}
TYPES = {"SOFTWARE_TEST": "软件学习测试", "PROVISIONAL_MODEL": "装配模型估计",
         "CALIBRATED_MODEL": "装配模型估计", "ROBODK_REPLAY_VERIFIED": "RoboDK 回放验证",
         "MODEL_ESTIMATED": "简化装配仿真／模型估计"}
SOFTWARE_SCENARIOS = {"software_test", "software_test_v1"}


def algorithm_name(algorithm):
    return {"masked_dqn": "DQN", "dqn": "DQN", "maskable_ppo": "PPO", "ppo": "PPO"}.get(algorithm, "NA")


def now():
    return datetime.now().astimezone()


def number(value, unit=""):
    if value is None or not math.isfinite(value):
        return "NA"
    return f"{value:.2f}{unit}"


def percent(value):
    return number(100 * value if value is not None else None, "%")


@contextmanager
def atomic_file(path, encoding="utf-8"):
    fd, temporary = tempfile.mkstemp(dir=path.parent, prefix=path.name + ".", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding=encoding, newline="") as handle:
            yield handle
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, path)
    finally:
        Path(temporary).unlink(missing_ok=True)


def write_csv(path, fields, rows):
    with atomic_file(path, encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({name: cell(row.get(name)) for name in fields})


def write_text(path, value):
    with atomic_file(path) as handle:
        handle.write(value)


def index_lock(root):
    cache = root / ".cache"
    cache.mkdir(exist_ok=True)
    return FileLock(str(cache / "training_results.lock"), timeout=10)


def results_directory(root):
    root = Path(root).resolve()
    directory = root / "训练结果"
    (directory / "学习测试").mkdir(parents=True, exist_ok=True)
    (directory / "真实装配").mkdir(exist_ok=True)
    (directory / "装配仿真").mkdir(exist_ok=True)
    with index_lock(root):
        if not (directory / "全部训练汇总.csv").exists():
            write_csv(directory / "全部训练汇总.csv", FIELDS, [])
        if not (directory / "最近一次结果.txt").exists():
            write_text(directory / "最近一次结果.txt", "暂无训练记录。\n")
    return directory


def open_results(root):
    directory = results_directory(root)
    os.startfile(str(directory))
    return directory


class _Tee:
    def __init__(self, stream, log):
        self.stream = stream
        self.log = log

    def write(self, message):
        self.log.write(message)
        return self.stream.write(message)

    def flush(self):
        self.log.flush()
        self.stream.flush()

    def __getattr__(self, name):
        return getattr(self.stream, name)


class SessionResult:
    def __init__(self, root, algorithm=None, scenario=None, evidence_level=None, run_id=None):
        self.root = Path(root).resolve()
        started_at = now()
        session_id = f"session_{uuid4().hex[:12]}"
        evidence_level = evidence_level or (
            "SOFTWARE_TEST" if scenario in SOFTWARE_SCENARIOS else
            "PROVISIONAL_MODEL" if scenario == "assembly_v1" else
            "MODEL_ESTIMATED" if scenario in {"assembly_demo_v1","assembly_demo_v2_900s"} else None
        )
        self.results = results_directory(self.root)
        section = "装配仿真" if scenario == "assembly_demo_v1" else "学习测试" if evidence_level == "SOFTWARE_TEST" else "真实装配"
        label = algorithm_name(algorithm) if algorithm is not None else "检查"
        self.folder = self.results / section / f"{started_at:%Y-%m-%d_%H-%M-%S}_{label}_{session_id}"
        if scenario=='assembly_demo_v2_900s':
            import json
            base=Path(os.environ.get('RL_NIGHT_RESULT') or json.loads((self.root/'working_stations/assembly_demo_v2_900s/data/session_root.json').read_text(encoding='utf-8'))['result_folder'])
            self.folder=base/'训练会话'/f"{started_at:%Y-%m-%d_%H-%M-%S}_{label}_{session_id}"
        self.folder.mkdir(parents=True)
        self.log_path = self.folder / "运行日志.txt"
        self.row = dict(run_id=run_id, session_id=session_id, algorithm=algorithm, scenario=scenario,
                        evidence_level=evidence_level, started_at=started_at.isoformat(),
                        result_folder=str(self.folder), actual_training_started=False,
                        train_wall_s=0.0, eval_wall_s=0.0, save_wall_s=0.0, steps_added=0,
                        episodes_completed=0)
        self.episodes_path = None
        self.evaluations = []
        self.finished = False

    @property
    def session_id(self):
        return self.row["session_id"]

    def bind_run(self, directory, meta):
        self.episodes_path = directory / "episodes.csv"
        self.row.update(run_id=meta["run_id"], evidence_level=meta["evidence_level"],
                        total_steps=meta.get("global_steps"),
                        cumulative_train_wall_s=meta.get("cumulative_train_wall_s"))

    def add_evaluation(self, steps, evaluation, final=False):
        phase = "final" if final else "validation"
        for result in evaluation["results"]:
            self.evaluations.append(dict(result, phase=phase, checkpoint_steps=steps,
                                         eval_seed=result["evaluation_seed"],
                                         policy_makespan_s=result["modeled_makespan_s"]))

    @contextmanager
    def recording(self):
        with self.log_path.open("a", encoding="utf-8", buffering=1) as log:
            log.write(f"会话 {self.session_id} | {cell(self.row['scenario'])} | {cell(self.row['evidence_level'])}\n")
            with redirect_stdout(_Tee(sys.stdout, log)), redirect_stderr(_Tee(sys.stderr, log)):
                try:
                    yield
                except (Exception, KeyboardInterrupt) as exc:
                    traceback.print_exc(file=log)
                    exc.result_folder = self.folder
                    exc.result_scenario = self.row["scenario"]
                    if not self.finished:
                        status = "not_started" if isinstance(exc, ReadinessError) or (
                            isinstance(exc, KeyboardInterrupt) and not self.row["actual_training_started"]
                        ) else "failed"
                        try:
                            self.finish(status, reason=type(exc).__name__)
                        except OSError as save_error:
                            traceback.print_exception(save_error, file=log)
                            print(f"结果保存失败。已有文件位于 {self.folder}", file=sys.stderr, flush=True)
                    raise

    def _episodes(self):
        if self.episodes_path is None or not self.episodes_path.exists():
            return []
        with self.episodes_path.open(encoding="utf-8-sig", newline="") as handle:
            return [dict(row, failure_reason=None if row["success"].lower() == "true" else row["termination_reason"])
                    for row in csv.DictReader(handle) if row["session_id"] == self.session_id]

    def resume_command(self):
        if not self.row.get("checkpoint_path"):
            return "NA"
        def quoted(value):
            return "'" + str(value).replace("'", "''") + "'"
        return (f"& {quoted(self.root / '.venv/Scripts/python.exe')} -u {quoted(self.root / 'main.py')} "
                f"resume --run-id {quoted(self.row['run_id'])} --minutes 1")

    def finish(self, status, reason=None):
        row = self.row
        row.update(status=status, ended_at=now().isoformat())
        episodes = self._episodes()
        row["episodes_completed"] = len(episodes)
        write_csv(self.folder / "每回合数据.csv", EPISODE_FIELDS, episodes)
        write_csv(self.folder / "评估对比.csv", EVALUATION_FIELDS, self.evaluations)
        command = self.resume_command()
        status_label = STATUS_LABELS[status]
        name = algorithm_name(row["algorithm"])
        lines = [
            f"算法 {name}",
            f"场景 {cell(row['scenario'])}",
            f"结果类型 {TYPES.get(row['evidence_level'], 'NA')}（{cell(row['evidence_level'])}）",
            f"本次状态 {status_label}",
            f"actual_training_started={str(row['actual_training_started']).lower()}",
            f"本次实际训练时间 {number(row.get('train_wall_s'), ' 秒')}",
            f"本次评估时间 {number(row.get('eval_wall_s'), ' 秒')}",
            f"本次保存时间 {number(row.get('save_wall_s'), ' 秒')}",
            f"累计训练时间 {number(row.get('cumulative_train_wall_s'), ' 秒')}",
            f"本次新增步数 {row['steps_added']}",
            f"累计步数 {cell(row.get('total_steps'))}",
            f"完成回合数 {len(episodes)}",
            f"验证成功率 {percent(row.get('eval_success_rate'))}",
        ]
        if row["evidence_level"] == "SOFTWARE_TEST":
            lines.extend(["", "以下工序时间仅属于软件示例，不代表实际产线"])
        elif row["evidence_level"] in {"PROVISIONAL_MODEL", "CALIBRATED_MODEL"}:
            lines.extend(["", "以下工序时间采用模型估计。"])
        lines.extend([
            f"规则基准时间 {number(row.get('baseline_makespan_s'), ' 秒')}",
            f"当前策略时间 {number(row.get('policy_makespan_s'), ' 秒')}",
            f"改善百分比 {number(row.get('improvement_pct'), '%')}",
            "完整产品装配时间 = NA",
            "实际产线改善率 = NA",
            "",
            f"结果目录 {self.folder}",
            f"继续训练方式 {command}",
        ])
        if reason:
            lines.append(f"结束原因 {reason}，详见运行日志.txt。")
        write_text(self.folder / "训练总结.txt", "\n".join(lines) + "\n")
        location = [
            f"run_id={cell(row['run_id'])}", f"session_id={self.session_id}",
            f"scenario={cell(row['scenario'])}", f"evidence_level={cell(row['evidence_level'])}",
            f"checkpoint_path={cell(row.get('checkpoint_path'))}",
        ]
        if row.get("checkpoint_path"):
            checkpoints = Path(row["checkpoint_path"]).parents[2] / "checkpoints"
            location.extend([
                f"latest={checkpoints / 'latest.pt'}（继续训练时读该实验最新进度）",
                f"best={checkpoints / 'best.pt'}（验证集表现最好的版本，用于评估）",
                f"续训命令（PowerShell） {command}",
            ])
        write_text(self.folder / "模型位置.txt", "\n".join(location) + "\n")
        summary = self.results / "全部训练汇总.csv"
        with index_lock(self.root):
            with summary.open(encoding="utf-8-sig", newline="") as handle:
                records = [old for old in csv.DictReader(handle) if old["session_id"] != self.session_id]
            records.append(dict(row, actual_training_started=str(row["actual_training_started"]).lower()))
            write_csv(summary, FIELDS, records)
            write_text(self.results / "最近一次结果.txt",
                       f"{status_label} | {name} | {cell(row['scenario'])}\n{self.folder}\n")
        if row['scenario'] == 'assembly_demo_v1':
            from src.demo.session_export import export_session
            export_session(self)
        self.finished = True
        print(f"{status_label} | 本次结果 {self.folder}", flush=True)
        if row.get("checkpoint_path"):
            menu = '装配训练窗口选 2' if row['scenario'] == 'assembly_demo_v1' else '主菜单选 3'
            print(f"续训可在{menu}，或在 PowerShell 运行\n{command}", flush=True)
