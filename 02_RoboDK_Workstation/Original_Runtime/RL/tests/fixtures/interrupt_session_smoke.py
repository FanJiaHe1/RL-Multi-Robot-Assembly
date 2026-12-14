"""Run as a separate Python process. Deliver actual SIGINT during real updates.

This validates the signal path without sending a console event to unrelated
applications. It does not emulate a physical keyboard press.
"""
from pathlib import Path
import json
import signal
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from src.agents.masked_dqn import MaskedDQN
from src.agents.maskable_ppo import SessionMaskablePPO
from src.training.train import train, resume

algo = sys.argv[1]
cls = MaskedDQN if algo == "dqn" else SessionMaskablePPO
method_name = "update" if algo == "dqn" else "train"
original = getattr(cls, method_name)
fired = False


def interrupted_method(self):
    global fired
    if not fired:
        fired = True
        signal.raise_signal(signal.SIGINT)
    return original(self)


setattr(cls, method_name, interrupted_method)
result = train(ROOT, algo, "software_test", minutes=1)
setattr(cls, method_name, original)
assert result["last_session"]["stop_reason"] == "user_interrupt"
steps_before = result["global_steps"]
result = resume(ROOT, result["run_id"], minutes=1, max_steps=256)
assert result["global_steps"] > steps_before
report = {"test": "subprocess_actual_SIGINT_and_resume", "run_id": result["run_id"],
                  "algorithm": result["algorithm"], "evidence_level": "SOFTWARE_TEST", "passed": True,
                  "global_steps": result["global_steps"], "gradient_updates": result["gradient_updates"],
                  "limitation": "Signal delivered with raise_signal inside standalone process, not physical keyboard automation"}
(ROOT / "reports").mkdir(exist_ok=True)
(ROOT / "reports" / f"Interrupt_{algo}_Test.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
print(json.dumps(report, ensure_ascii=False))
