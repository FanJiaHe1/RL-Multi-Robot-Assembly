"""Software-only acceptance of presentation and periodic persistence invariants."""
from pathlib import Path
from unittest import mock
import contextlib
import csv
import hashlib
import io
import json
import re
import shutil
import tempfile
import unittest
import yaml
from src.reporting.csv_logger import CSVLogger
from src.training.train import train, resume
from src.training.checkpointing import atomic_torch_save
from src.core.task_graph import ReadinessError

ROOT = Path(__file__).resolve().parents[1]


class AcceptanceTests(unittest.TestCase):
    def test_periodic_checkpoints_and_final_dashboard_match_csv(self):
        with tempfile.TemporaryDirectory(prefix='acceptance_', dir=ROOT / 'tests') as temporary:
            root = Path(temporary)
            shutil.copytree(ROOT / 'config', root / 'config')
            (root / 'tests/fixtures').mkdir(parents=True)
            shutil.copy2(ROOT / 'tests/fixtures/software_test.yaml', root / 'tests/fixtures/software_test.yaml')
            for algo in ('dqn', 'ppo'):
                cfg = root / f'config/{algo}.yaml'
                data = yaml.safe_load(cfg.read_text(encoding='utf-8'))
                data.update(checkpoint_seconds=0.001, evaluation_steps=100000)
                cfg.write_text(yaml.safe_dump(data), encoding='utf-8')
                writes = []
                def tracked(payload, path):
                    writes.append((Path(path).name, payload['global_steps'], payload['session_id']))
                    return atomic_torch_save(payload, path)
                output = io.StringIO()
                with mock.patch('src.training.train.atomic_torch_save', side_effect=tracked), contextlib.redirect_stdout(output):
                    meta = train(root, algo, 'software_test', minutes=1, max_steps=512)
                latest = [(name, steps) for name, steps, _ in writes if name == 'latest.pt']
                self.assertGreater(len(latest), 1)
                self.assertTrue(any(steps < meta['global_steps'] for _, steps in latest))
                self.assertEqual(latest[-1][1], meta['global_steps'])
                directory = Path(meta['latest_checkpoint']).parents[1]
                rows = CSVLogger(directory).read('sessions')
                final = rows[-1]
                dashboard = [line for line in output.getvalue().splitlines() if '已保存 | 本次训练' in line][-1]
                self.assertIn(f"累计训练 {float(final['cumulative_train_wall_s']):.2f} 秒", dashboard)
                self.assertIn(f"本次训练 {float(final['train_wall_s']):.2f} 秒", dashboard)
                self.assertIn(f"累计步数 {int(final['global_steps_end'])}", dashboard)
                self.assertEqual(final['evidence_level'], 'SOFTWARE_TEST')
                with (root / '训练结果/全部训练汇总.csv').open(encoding='utf-8-sig', newline='') as f:
                    exported = list(csv.DictReader(f))[-1]
                folder = Path(exported['result_folder'])
                self.assertEqual(exported['session_id'], final['session_id'])
                self.assertEqual(exported['train_wall_s'], final['train_wall_s'])
                self.assertEqual(exported['total_steps'], final['global_steps_end'])
                self.assertEqual(exported['checkpoint_path'], final['checkpoint_path'])
                self.assertIn(f"本次实际训练时间 {float(final['train_wall_s']):.2f} 秒", (folder / '训练总结.txt').read_text(encoding='utf-8'))
                checkpoint = Path(exported['checkpoint_path'])
                fingerprint = hashlib.sha256(checkpoint.read_bytes()).hexdigest()
                with contextlib.redirect_stdout(io.StringIO()):
                    continued = resume(root, meta['run_id'], minutes=1, max_steps=128)
                self.assertNotEqual(continued['result_folder'], str(folder))
                self.assertEqual(hashlib.sha256(checkpoint.read_bytes()).hexdigest(), fingerprint)
                self.assertGreater(continued['global_steps'], meta['global_steps'])
                new_folder = Path(continued['result_folder'])
                self.assertEqual({p.name for p in new_folder.iterdir()}, {'训练总结.txt', '每回合数据.csv', '评估对比.csv', '运行日志.txt', '模型位置.txt', 'Training_Progress.csv'})
                with (new_folder/'Training_Progress.csv').open(encoding='utf-8-sig',newline='') as f:
                    progress=list(csv.DictReader(f))
                self.assertEqual(int(progress[-1]['total_steps']),continued['global_steps'])
                with (new_folder / '每回合数据.csv').open(encoding='utf-8-sig', newline='') as f:
                    episodes = list(csv.DictReader(f))
                authoritative = [r for r in CSVLogger(directory).read('episodes') if r['session_id'] == continued['sessions'][-1]]
                self.assertEqual(len(episodes), len(authoritative))
                self.assertLess(len(episodes), len(CSVLogger(directory).read('episodes')))

    def test_blocked_and_failed_requests_keep_truthful_records(self):
        with tempfile.TemporaryDirectory(prefix='failed_export_', dir=ROOT / 'tests') as temporary:
            root = Path(temporary)
            for exception, expected in [(ReadinessError('missing operation'), 'not_started'),
                                        (RuntimeError('controlled acceptance error'), 'failed')]:
                with mock.patch('src.training.train.AssemblyEnv', side_effect=exception), contextlib.redirect_stdout(io.StringIO()):
                    with self.assertRaises(type(exception)):
                        train(root, 'dqn', 'assembly_v1', minutes=0.1)
                with (root / '训练结果/全部训练汇总.csv').open(encoding='utf-8-sig', newline='') as f:
                    record = list(csv.DictReader(f))[-1]
                self.assertEqual(record['status'], expected)
                self.assertEqual(record['actual_training_started'], 'false')
                self.assertEqual(record['checkpoint_path'], 'NA')
                self.assertEqual(record['episodes_completed'], '0')
                folder = Path(record['result_folder'])
                self.assertIn(str(exception), (folder / '运行日志.txt').read_text(encoding='utf-8'))
                self.assertFalse((root / 'runs').exists())


if __name__ == '__main__':
    unittest.main()
