"""Fail-closed real-assembly integration tests; no training and no robot calls."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from src.assembly.integration import binding_specs, require_full_baseline, validate_action
from src.assembly.first_feed import run_first_feed
from src.backends.robodk_backend import DispatchRejected, RoboDKExecutionBackend
from src.core.action_registry import ActionRegistry
from src.core.task_graph import ReadinessError

ROOT = Path(__file__).resolve().parents[1]


class RealAssemblyGuards(unittest.TestCase):
    def test_partial_bindings_never_promote_complete_actions_or_time(self):
        actions = json.loads((ROOT / 'config/actions.yaml').read_text(encoding='utf-8'))['actions']
        self.assertEqual([a['action_id'] for a in actions], list(range(23)))
        registry = ActionRegistry(actions)
        self.assertEqual(registry.diagnostic_scope(0), 'base_transfer')
        self.assertEqual(registry.diagnostic_scope(17), 'first_feed_17')
        for action in actions:
            self.assertNotEqual(action['verification_status'], 'VERIFIED_EXECUTABLE')
            self.assertIsNone(action['duration_model']['duration_s'])
        with self.assertRaises(ReadinessError):
            registry.diagnostic_scope(9)

    def test_unknown_or_reference_only_action_never_connects(self):
        with patch.object(RoboDKExecutionBackend, 'connect') as connect:
            for action in [-1, 23, True, 1, 9, 20, 21, 22]:
                with self.assertRaises((DispatchRejected, ReadinessError)):
                    validate_action(ROOT, action)
            connect.assert_not_called()

    def test_tampered_diagnostic_route_rejected(self):
        data = json.loads((ROOT / 'config/actions.yaml').read_text(encoding='utf-8'))
        data['actions'][0]['robodk_binding']['diagnostic_scope'] = 'arbitrary_source_macro'
        with patch('src.assembly.integration.read', return_value=data), patch.object(RoboDKExecutionBackend, 'connect') as connect:
            with self.assertRaises(DispatchRejected):
                validate_action(ROOT, 0)
            connect.assert_not_called()

    def test_first_feed_requires_owner_and_exact_initial_state(self):
        with tempfile.TemporaryDirectory() as d:
            b = RoboDKExecutionBackend(d)
            with self.assertRaises(DispatchRejected):
                run_first_feed(b, 17)
            p = Path(d) / 'data/reset_initial_fingerprint.json'
            p.parent.mkdir()
            p.write_text('{"joints": [0]}', encoding='utf-8')
            with patch.object(b, '_assert_owner'), patch.object(b, 'snapshot', return_value={'joints': [10]}):
                with self.assertRaisesRegex(DispatchRejected, 'exact validated initial'):
                    run_first_feed(b, 17)

    def test_missing_full_baseline_never_authorizes_training(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ReadinessError):
                require_full_baseline(d)

    def test_dqn_and_ppo_cannot_create_optimizer_even_if_model_readiness_is_bypassed(self):
        from src.training.train import train
        class StubEnv:
            def close(self): pass
        with tempfile.TemporaryDirectory() as d, patch('src.training.train.AssemblyEnv', return_value=StubEnv()), \
             patch('src.training.train._session') as optimizer_session, contextlib.redirect_stdout(io.StringIO()):
            for algo in ('dqn', 'ppo'):
                with self.assertRaises(ReadinessError):
                    train(d, algo, scenario='assembly_v1', minutes=.01)
            optimizer_session.assert_not_called()

    def test_partial_proof_does_not_authorize_full_baseline(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / 'data').mkdir()
            (root / 'config').mkdir()
            for name in ('actions.yaml', 'tasks.yaml', 'environment.yaml', 'resources.yaml'):
                (root / 'config' / name).write_bytes((ROOT / 'config' / name).read_bytes())
            (root / 'data/Full_Assembly_Baseline_Validated.json').write_text(json.dumps({
                'status': 'PASS', 'scope': 'base_transfer', 'product_complete': True,
                'assembly_makespan_s': 23.6}), encoding='utf-8')
            with self.assertRaises(ReadinessError):
                require_full_baseline(root)

    def test_m5_m6_and_screw_contract_are_preserved(self):
        tasks = json.loads((ROOT / 'config/tasks.yaml').read_text(encoding='utf-8'))['tasks']
        table = {t['task_id']: t for t in tasks}
        self.assertIn('M5_INTERFACE_GATE', table['M6']['predecessors'])
        self.assertIn('M6_INTERFACE_GATE', table['M7']['predecessors'])
        self.assertIn('M5_INTERFACE_GATE', table['OUTPUT']['predecessors'])
        for i in range(9, 15):
            self.assertIsNone(binding_specs()[i]['production_callable'])

    def test_trace_restores_api_methods_after_error_and_does_not_invent_time(self):
        from robodk.robolink import Item
        from src.assembly.motion_trace import motion_trace
        class Fake:
            item = 42
            def Name(self): return 'GRIPPER'
        def failing(*args, **kwargs):
            raise RuntimeError('test failure')
        with tempfile.TemporaryDirectory() as d, patch.object(Item, 'setJoints', failing):
            path = Path(d) / 'trace.json'
            with self.assertRaises(RuntimeError):
                with motion_trace(path, 'test'):
                    Item.setJoints(Fake(), [10])
            self.assertIs(Item.setJoints, failing)
            trace = json.loads(path.read_text(encoding='utf-8'))
            self.assertEqual(trace['executed_motion_count'], 0)
            self.assertIsNone(trace['complete_macro_duration_s'])
            self.assertIsNone(trace['records'][0]['process_duration_s'])
            self.assertEqual(trace['status'], 'INTERRUPTED_OR_FAILED')


if __name__ == '__main__':
    unittest.main()
