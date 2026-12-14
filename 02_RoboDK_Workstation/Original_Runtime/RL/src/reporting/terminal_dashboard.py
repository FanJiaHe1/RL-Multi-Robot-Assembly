"""Compact progress based on the same data as the session export."""
from datetime import timedelta
import time

from src.reporting.session_results import algorithm_name, number, percent


class Dashboard:
    def __init__(self, seconds=3):
        self.seconds = seconds
        self.last = 0

    def update(self, row, phase, force=False):
        now = time.perf_counter()
        if not force and now - self.last < self.seconds:
            return False
        self.last = now
        software = row["evidence_level"] == "SOFTWARE_TEST"
        scene = row["scenario"] + ("（软件示例）" if software else "（装配模型）")
        fields = [f"{algorithm_name(row['algorithm'])} · {scene} · {phase}"]
        if phase == "已保存":
            fields.extend([
                f"本次训练 {number(row['train_wall_s'], ' 秒')}",
                f"评估 {number(row['eval_wall_s'], ' 秒')}",
                f"保存 {number(row['save_wall_s'], ' 秒')}",
                f"累计训练 {number(row['cumulative_train_wall_s'], ' 秒')}",
                f"完成回合 {row['episodes_completed']}",
            ])
        else:
            elapsed = str(timedelta(seconds=int(row["train_wall_s"]))).zfill(8)
            fields.extend([f"本次已训练 {elapsed}", f"本次回合 {row['episodes_completed'] + 1}"])
            if "epsilon" in row:
                fields.append(f"epsilon {number(row['epsilon'])} / loss {number(row['loss'])}")
        fields.extend([
            f"累计步数 {row['total_steps']}",
            f"优化器更新次数 {row.get('optimizer_steps', row.get('updates', 'NA'))}",
            f"最近平均奖励 {number(row.get('recent_mean_reward'))}",
            f"最近成功率 {percent(row.get('recent_success_rate'))}",
            f"验证成功率 {percent(row.get('eval_success_rate'))}",
            f"{'示例任务时间' if software else '模型任务时间'} {number(row.get('policy_makespan_s'), ' 秒')}",
            "产线装配时间 NA",
        ])
        if row['scenario'] == 'assembly_demo_v1':
            fields.extend(['模式：模型训练','模型速度：60%',f"规则模型基准 {number(row.get('baseline_makespan_s'),' 秒')}",'证据：简化装配仿真','实机时间：未测量'])
            fields.extend([f"周期改善 {number(row.get('improvement_pct'), '%')}", f"best checkpoint {row.get('best_checkpoint') or 'NA'}"])
            if 'demo_components' in row:
                fields.extend([f"当前工序 {row['demo_current']}",f"组件 {row['demo_components']}/9",f"螺钉 {row['demo_screws']}/32",f"本回合模型时钟 {row['demo_clock']:.2f} 秒"])
        if row['scenario']=='assembly_demo_v2_900s':
            t=row.get('policy_makespan_s')
            fields.extend(['模型参考速度70%',f"种子 {row.get('seed')}",f"会话 {row.get('session_id')}",
                f"本会话预算 {number(row.get('session_budget_s'),'s')} / 剩余 {number(row.get('session_remaining_s'),'s')}",
                f"900秒目标差值 {number(max(0,t-900) if t is not None else None,'s')}",f"保存位置 {row['result_folder']}"])
        if force and phase != "已保存":
            print(f"本次保存目录 {row['result_folder']}", flush=True)
        print(" | ".join(fields), flush=True)
        return True
