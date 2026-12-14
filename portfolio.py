"""Entry points for Group 14's archived code. No training or 3D connection by default."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parent
RT = ROOT / "02_RoboDK_Workstation/Original_Runtime"
sys.path[:0] = [str(RT / "Environment"), str(ROOT / "03_Buffer_Controller")]
import portable as project

RL, DEMO = project.RL, project.DEMO
ASSETS = project.read(ROOT / "simulation/local_assets.json")


def verify():
    from src.demo_v2.frozen import verify as frozen
    pins = frozen(RL)["files"]
    runtime = project.read(ROOT / "Manifests/Frozen_Invariants.json")["runtime_files"]
    for name, expected in runtime.items():
        if project.digest(RT / name) != expected:
            raise ValueError("Runtime mismatch: " + name)
    print(f"Verified {len(pins)} frozen inputs and {len(runtime)} replay inputs.")


def buffer_test():
    from buffer_inventory import Inventory
    from simplified_buffer import TrayBuffer, CELL_IDS
    link = Mock()
    link.Item.side_effect = lambda name, *args: Mock(**{'Name.return_value': name, 'Valid.return_value': True})
    buf = TrayBuffer(link)
    for i in range(36):
        slot = buf.inventory.next_slot()
        if slot != divmod(i, 6):
            raise AssertionError(slot)
        buf.inventory.put(slot, i)
    for slot, identity in [((0, 0), 36), ((5, 5), 0)]:
        try:
            buf.inventory.put(slot, identity)
        except ValueError:
            continue
        raise AssertionError("Unexpected overwrite")
    if not buf.inventory.full or buf.inventory.next_slot() is not None or buf.stage() is not False:
        raise AssertionError("Missing full-buffer interlock")
    link.setParam.assert_called_with("buffer_full", "1")
    buf.inventory = Inventory()
    buf.inventory.put((0, 0), 0)
    try:
        buf.inventory.put((0, 1), 0)
    except ValueError:
        pass
    else:
        raise AssertionError("Duplicate ID accepted")
    if buf.inventory.next_slot() != (0, 1) or len(set(CELL_IDS)) != 6:
        raise AssertionError("Reset/index failure")
    print("Inventory, six levels, 36 slots, rejection of item 37 and reset passed (mock link).")


def evaluate():
    from src.training.evaluate import rollout
    from src.envs.assembly_env import AssemblyEnv
    import torch
    torch.set_num_threads(1)
    reference = project.read(RT / "Results/PPO_Selected_Policy.json")["result"]
    row, kind = project.chosen("ppo")
    env, policy, payload, _ = project.load_policy(row, kind)
    try:
        print("PPO steps", payload["global_steps"], "observations", env.observation_space.shape,
              "actions", env.action_space.n)
        for seed in (202, 203, 204):
            result = rollout(env, policy, seed)
            fields = ["success", "modeled_makespan_s", "tasks_completed", "screws_completed",
                      "config_hash", "invalid_actions", "safety_rejections"]
            if seed == 202:
                fields.append("action_trace")
            mismatch = [k for k in fields if reference[k] != result[k]]
            if mismatch or not result["success"]:
                raise RuntimeError(f"Seed {seed}: {mismatch}")
            print("PPO", seed, len(result["action_trace"]), "decisions",
                  round(result["modeled_makespan_s"], 3), "model s, passed")
        for scenario in ("assembly_demo_v1", project.SCENARIO):
            rule_env = AssemblyEnv(scenario, root=RL)
            try:
                res = rollout(rule_env, "baseline_fixed", 202)
                if not res["success"]:
                    raise RuntimeError("Rule failed")
                print(scenario, "fixed rule", round(res["modeled_makespan_s"], 3), "model s")
            finally:
                rule_env.close()
    finally:
        env.close()


def assets(source=None):
    for name, expected in ASSETS.items():
        target = (ROOT / name).resolve()
        if not target.is_relative_to(ROOT) or target.suffix.lower() not in {".rdk", ".stl", ".urdf"}:
            raise ValueError(name)
        if source and not target.exists():
            src = (source / name).resolve()
            if not src.is_relative_to(source) or not src.is_file() or project.digest(src) != expected:
                raise ValueError(f"Missing or mismatched release input: {name}")
            target.parent.mkdir(parents=True, exist_ok=True)
            with src.open("rb") as reader, target.open("xb") as writer:
                shutil.copyfileobj(reader, writer)
        if not target.exists() or project.digest(target) != expected:
            raise SystemExit("Restore the authorised release first. Missing or changed: " + name)
    print(len(ASSETS), "local-only assets verified")


def prepare():
    assets()
    for path in (DEMO / "config/paths.yaml", DEMO / "source/Environment/local_settings.json"):
        if not path.exists():
            shutil.copyfile(str(path) + ".template", path)
    (ROOT / "05_Test_Results").mkdir(exist_ok=True)
    (RL / ".cache").mkdir(exist_ok=True)
    # May run without a desktop licence. Only prepare the local working copy.
    project.write(DEMO / "preserved_inputs.json",
                  {k: v for k, v in project.read(DEMO / "frozen_manifest.json")["files"].items()})
    import start_simplified_simulation as sim
    from src.demo_v2.common import prepare as stage, geometry_code_hashes
    from src.demo_v2.parameters import parameter_hash
    from src.assembly.first_feed import copied_helpers
    cache = project.read(DEMO / "data/trajectory_cache.json")
    if cache["parameter_hash"] != parameter_hash() or cache["geometry_code_hashes"] != geometry_code_hashes():
        raise ValueError("Motion code or parameters changed")
    if cache["layout_sha256"] != project.digest(DEMO / "data/layout_spec.json"):
        raise ValueError("Layout changed")
    backend = stage()
    with backend.ownership(), copied_helpers(backend):
        backend.verify_integrity()
    sim.hooked_play(None)
    print("Replay inputs and hooks checked offline. No RoboDK process launched.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["check", "evaluate", "buffer-test", "restore",
                                         "preflight", "play", "capacity", "train", "resume"])
    parser.add_argument("--source", type=Path)
    parser.add_argument("--algorithm", choices=["ppo", "dqn"], default="ppo")
    parser.add_argument("--minutes", type=float, default=20)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--run-id")
    args = parser.parse_args()
    if args.action == "buffer-test":
        return buffer_test()
    verify()
    if args.action == "check":
        from src.agents import masked_dqn, maskable_ppo, rule_based
        from src.training import train
        from src.envs.assembly_env import AssemblyEnv
        buffer_test()
    elif args.action == "evaluate":
        evaluate()
    elif args.action == "restore":
        if not args.source:
            parser.error("Supply --source pointing to the extracted authorised release")
        assets(args.source.resolve())
    elif args.action in ("preflight", "play", "capacity"):
        prepare()
        if args.action != "preflight":
            os.environ["IAR_ROBODK_EXE"] = project.robodk_executable(True)
            os.environ["PYTHONPATH"] = str(ROOT / "03_Buffer_Controller")
            script = ("start_simplified_simulation.py" if args.action == "play"
                      else "04_Test_Scripts/test_simplified_capacity.py")
            subprocess.run([sys.executable, "-B", str(ROOT / script)], cwd=ROOT, check=True)
    else:
        from src.training.train import train, resume
        (RL / ".cache").mkdir(exist_ok=True)
        if args.action == "train":
            print(train(RL, args.algorithm, project.SCENARIO, args.minutes, args.seed))
        else:
            if not args.run_id or Path(args.run_id).name != args.run_id or args.run_id in (".", ".."):
                parser.error("Supply --run-id of a locally trained run")
            print(resume(RL, args.run_id, args.minutes))


if __name__ == "__main__":
    main()


