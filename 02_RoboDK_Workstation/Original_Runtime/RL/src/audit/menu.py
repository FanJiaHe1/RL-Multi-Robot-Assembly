"""Interactive entry points with explicit scenario selection."""
from datetime import datetime
import json
import math

from src.audit.readiness import assembly_error
from src.reporting.session_results import algorithm_name, number


def training_minutes():
    while True:
        value = input("本次训练分钟数 [1] > ").strip() or "1"
        try:
            minutes = float(value)
            if math.isfinite(minutes) and minutes > 0:
                return minutes
        except ValueError:
            pass
        print("请输入大于零的分钟数，例如 1 或 0.1。")


def choose_run(root):
    entries = []
    for path in (root / "runs").glob("**/run.json"):
        if not (path.parent / "checkpoints/latest.pt").is_file():
            continue
        try:
            meta = json.loads(path.read_text(encoding="utf-8"))
            if meta.get("resumable") is False:
                continue
            last_session = meta.get("last_session") or {}
            ended = last_session.get("ended_at") or meta["created_at"]
            date = datetime.fromisoformat(ended).astimezone()
            entries.append((date, path.parent.name, meta))
        except (OSError, ValueError, TypeError, KeyError):
            print(f"无法读取实验 {path.parent.name} 的摘要。")
    entries.sort(key=lambda item: item[0], reverse=True)
    if not entries:
        print("暂无可用模型。先从菜单 1 或 2 开始学习测试。")
        return None
    for index, (date, _, meta) in enumerate(entries, start=1):
        print(f"{index:>2}. {algorithm_name(meta['algorithm'])} | {meta['scenario']} | "
              f"{date:%m-%d %H:%M} | {meta.get('global_steps', 'NA')} 步")
    choice = input("选择编号，按回车返回 > ").strip()
    if not choice:
        return None
    if not choice.isdecimal() or not 1 <= int(choice) <= len(entries):
        print("编号无效。")
        return None
    return entries[int(choice) - 1][1]


def show_baselines(result):
    print(f"{result['scenario']} | {result['evidence_level']} | 产线装配时间 NA")
    for name, metrics in result["results"].items():
        print(f"{name}  {number(metrics['modeled_makespan_s'], ' 秒')}")


def run_menu(root, execute):
    production = ("真实装配暂不可训练，选择 5 查看待补齐项。" if assembly_error(root) else
                  "真实装配模型已通过运行检查，选择 5 进入。")
    while True:
        print(
            "\n三机器人 RL 调度\n"
            "学习测试可运行，用于验证算法和操作流程。训练在事件环境中进行，RoboDK 不会随训练步运动。\n"
            f"{production}\n"
            "RoboDK 可验证底盘和五类供料的局部接口；完整装配尚未通过。\n\n"
            "1. 学习测试 · 训练 DQN\n"
            "2. 学习测试 · 训练 PPO\n"
            "3. 继续上次训练\n"
            "4. 打开训练结果文件夹\n"
            "5. 真实装配 · 检查状态 / 达到条件后训练\n"
            "6. 规则基准与模型评估\n"
            "7. RoboDK 局部动作复验\n"
            "0. 退出",
            flush=True,
        )
        try:
            choice = input("选择 > ").strip()
            if choice == "0":
                return
            if choice in {"1", "2"}:
                algorithm = "dqn" if choice == "1" else "ppo"
                print("场景 software_test（软件示例）")
                execute(["train", "--algo", algorithm, "--scenario", "software_test",
                         "--minutes", str(training_minutes())], interactive=True)
            elif choice == "3":
                execute(["resume"], interactive=True)
            elif choice == "4":
                execute(["results", "--open"], interactive=True)
            elif choice == "5":
                execute(["assembly"], interactive=True)
            elif choice == "6":
                selection = input("1. 学习测试规则基准  2. 评估模型  0. 返回 > ").strip()
                if selection == "1":
                    execute(["baseline", "--scenario", "software_test"], interactive=True)
                elif selection == "2":
                    execute(["evaluate"], interactive=True)
            elif choice == "7":
                selection = input("1. A 带 130 mm  2. 底盘转运  3. 六个局部接口  4. 完整 Reset\n"
                                  "5. 23 动作审计  6. 完整规则装配预检  0. 返回 > ").strip()
                scope = {"1": "right_infeed_130", "2": "base_transfer"}.get(selection)
                if scope:
                    execute(["replay", "--scope", scope], interactive=True)
                elif selection == '3':
                    execute(['validate', '--scope', 'interfaces'], interactive=True)
                elif selection == '4':
                    execute(['validate', '--scope', 'reset'], interactive=True)
                elif selection == '5':
                    execute(['assembly-audit'], interactive=True)
                elif selection == '6':
                    execute(['baseline', '--backend', 'robodk'], interactive=True)
            else:
                print("请选择菜单中的编号。")
        except EOFError:
            return
        except KeyboardInterrupt:
            print("\n已返回菜单。")
