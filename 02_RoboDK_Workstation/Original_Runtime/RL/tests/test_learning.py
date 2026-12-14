"""SOFTWARE_TEST only. All training artifacts live under temporary RL folders."""
import contextlib
import csv
import io
import json
from pathlib import Path
import shutil
import signal
import tempfile
import unittest
from unittest import mock
import numpy as np
import torch
import yaml
from src.agents.masked_dqn import MaskedDQN
from src.agents.maskable_ppo import SessionMaskablePPO, make_ppo
from src.envs.assembly_env import AssemblyEnv
from src.reporting.csv_logger import CSVLogger
from src.reporting.comparison import improvement
from src.training.checkpointing import atomic_torch_save, hashes, load_checkpoint, validate_hashes
from src.training.evaluate import rollout
from src.training.train import train, resume

ROOT = Path(__file__).resolve().parents[1]


class MaskedDQNTests(unittest.TestCase):
    def setUp(self):
        torch.set_num_threads(1)
        self.config = yaml.safe_load((ROOT / "config/dqn.yaml").read_text(encoding="utf-8"))
        self.config.update(batch_size=4)
        self.agent = MaskedDQN(3, 3, self.config)

    def test_exploration_and_greedy_masks(self):
        mask = np.array([False, True, False])
        for _ in range(200):
            self.assertEqual(self.agent.select_action(np.zeros(3), mask), 1)
        with torch.no_grad():
            for p in self.agent.online.parameters():
                p.fill_(0)
            self.agent.online[-1].bias.copy_(torch.tensor([999.0, 2.0, 998.0]))
        self.assertEqual(self.agent.select_action(np.zeros(3), mask, deterministic=True), 1)
        with self.assertRaises(ValueError):
            self.agent.select_action(np.zeros(3), np.zeros(3, bool))

    def test_td_mask_terminal_and_timeout(self):
        q = torch.tensor([[100.0, 3.0, 900.0], [100., 2., 9.], [100., 4., 9.]])
        masks = torch.tensor([[False, True, False], [False, False, False], [False, True, False]])
        target = self.agent.masked_targets(torch.tensor([1., 2., 3.]), q, torch.tensor([False, True, False]), masks)
        self.assertTrue(torch.isfinite(target).all())
        self.assertEqual(target.tolist(), [4., 2., 7.])
        # A timeout is not terminal. Its final observation/mask must bootstrap.
        self.agent.remember(np.zeros(3), 1, 3, np.ones(3), False, True, masks[2].numpy())
        self.assertTrue(self.agent.buffer[-1][5])
        self.assertFalse(self.agent.buffer[-1][4])

    def test_actual_gradient_update_and_buffer_restore(self):
        before = [p.detach().clone() for p in self.agent.online.parameters()]
        for i in range(4):
            self.agent.remember(np.zeros(3), 1, 1, np.ones(3), True, False, np.zeros(3, bool))
        loss = self.agent.update()
        self.assertTrue(np.isfinite(loss))
        self.assertTrue(any(not torch.equal(a,b) for a,b in zip(before,self.agent.online.parameters())))
        self.agent.global_steps = 1900
        restored = MaskedDQN(3, 3, self.config)
        restored.load_state_dict(self.agent.state_dict())
        self.assertEqual(len(restored.buffer), 4)
        self.assertEqual(restored.epsilon, self.agent.epsilon)
        self.assertEqual(restored.updates, 1)

    def test_hash_mismatch_refused(self):
        with self.assertRaisesRegex(ValueError, "VERSION_MISMATCH"):
            validate_hashes({"schema_hash":"old"}, {"schema_hash":"new"})

    def test_failures_and_mixed_scopes_have_no_improvement(self):
        base = dict(success=True, modeled_makespan_s=16, scenario_id="test", scope="test", evidence_level="SOFTWARE_TEST",
                    task_graph_hash="graph1", duration_model_hash="duration1", config_hash="config1")
        self.assertIsNone(improvement(base, dict(base, success=False, modeled_makespan_s=None)))
        self.assertIsNone(improvement(base, dict(base, evidence_level="CALIBRATED_MODEL", modeled_makespan_s=1)))
        self.assertEqual(improvement(base, dict(base, modeled_makespan_s=14)), 12.5)
        incomplete = dict(base)
        del incomplete["task_graph_hash"]
        self.assertIsNone(improvement(incomplete, incomplete))


class TrainingIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix="learning_test_", dir=ROOT / "tests")
        cls.root = Path(cls.tmp.name)
        (cls.root / "tests/fixtures").mkdir(parents=True)
        shutil.copytree(ROOT / "config", cls.root / "config")
        shutil.copy(ROOT / "tests/fixtures/software_test.yaml", cls.root / "tests/fixtures/software_test.yaml")
        for name in ("dqn", "ppo"):
            path = cls.root / f"config/{name}.yaml"
            conf = yaml.safe_load(path.read_text(encoding="utf-8"))
            conf.update(evaluation_steps=128)
            if name == "ppo":
                conf.update(n_steps=64, batch_size=32, n_epochs=2)
            path.write_text(yaml.safe_dump(conf), encoding="utf-8")

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def _train_resume(self, algo):
        with contextlib.redirect_stdout(io.StringIO()):
            meta = train(self.root, algo, "software_test", minutes=1, max_steps=256)
            first = load_checkpoint(meta["latest_checkpoint"])
            continued = resume(self.root, meta["run_id"], minutes=1, max_steps=128)
        second = load_checkpoint(continued["latest_checkpoint"])
        self.assertGreater(second["global_steps"], first["global_steps"])
        self.assertGreater(second["cumulative_train_wall_s"], first["cumulative_train_wall_s"])
        self.assertEqual(len(continued["sessions"]), 2)
        self.assertGreater(continued["gradient_updates"], 0)
        if algo == "dqn":
            self.assertGreater(len(second["agent"]["replay_buffer"]), len(first["agent"]["replay_buffer"]))
            self.assertLess(second["agent"]["epsilon"], first["agent"]["epsilon"])
        directory = Path(continued["latest_checkpoint"]).parents[1]
        sessions = CSVLogger(directory).read("sessions")
        self.assertEqual(int(sessions[-1]["global_steps_end"]), second["global_steps"])
        self.assertEqual(float(sessions[-1]["cumulative_train_wall_s"]), second["cumulative_train_wall_s"])
        self.assertTrue(all(row["evidence_level"] == "SOFTWARE_TEST" for row in sessions))
        return continued

    def test_dqn_real_short_session_and_resume(self):
        self._train_resume("dqn")

    def test_ppo_real_update_masked_eval_and_resume(self):
        self._train_resume("ppo")

    def test_dqn_ctrl_c_saves_without_fake_episode_failure(self):
        original = MaskedDQN.update
        fired = []
        def signal_after_update(agent):
            result = original(agent)
            if not fired:
                fired.append(True)
                signal.raise_signal(signal.SIGINT)
            return result
        with mock.patch.object(MaskedDQN, "update", signal_after_update), contextlib.redirect_stdout(io.StringIO()):
            meta = train(self.root, "dqn", "software_test", minutes=1)
        self.assertEqual(meta["last_session"]["stop_reason"], "user_interrupt")
        self.assertTrue(Path(meta["latest_checkpoint"]).exists())
        rows = CSVLogger(Path(meta["latest_checkpoint"]).parents[1]).read("episodes")
        self.assertTrue(all(r["termination_reason"] != "user_interrupt" for r in rows))

    def test_ppo_ctrl_c_waits_for_update_boundary(self):
        original = SessionMaskablePPO.train
        fired = []
        def signal_during_train(model):
            if not fired:
                fired.append(True)
                signal.raise_signal(signal.SIGINT)
            return original(model)
        with mock.patch.object(SessionMaskablePPO, "train", signal_during_train), contextlib.redirect_stdout(io.StringIO()):
            meta = train(self.root, "ppo", "software_test", minutes=1)
        self.assertEqual(meta["last_session"]["stop_reason"], "user_interrupt")
        self.assertEqual(meta["last_session"]["discarded_rollout_steps"], 0)
        self.assertGreater(meta["gradient_updates"], 0)


if __name__ == "__main__":
    unittest.main()
