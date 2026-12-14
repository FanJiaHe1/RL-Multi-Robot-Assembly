import copy
import json
from pathlib import Path
import unittest
import numpy as np
from gymnasium.utils.env_checker import check_env
from src.core.action_registry import ActionRegistry
from src.core.task_graph import TaskGraph, ReadinessError
from src.core.state_mapping import validate_initial_mapping
from src.core.state_store import StateStore
from src.envs.assembly_env import AssemblyEnv, load_scenario


def play(env, priority=False):
    env.reset(seed=7)
    rewards = []
    while True:
        legal = np.flatnonzero(env.action_masks())
        aid = min(legal, key=lambda i: env.actions[i]['priority']) if priority else int(legal[0])
        _, reward, terminal, truncated, info = env.step(int(aid))
        rewards.append(reward)
        if terminal or truncated:
            return info, rewards


class CoreTests(unittest.TestCase):
    def test_hand_calculated_global_makespan(self):
        env = AssemblyEnv('software_test')
        fixed, rewards = play(env)
        self.assertTrue(fixed['success'])
        self.assertEqual(fixed['modeled_makespan_s'], 16.0)
        self.assertEqual(sum(fixed['robot_active_s'].values()), 19.0)
        self.assertAlmostEqual(sum(rewards), 2.0 - 16.0 / 16.0)
        ready, _ = play(env, priority=True)
        self.assertEqual(ready['modeled_makespan_s'], 14.0)

    def test_gymnasium_contract_and_fixed_dimensions(self):
        env = AssemblyEnv('software_test')
        check_env(env, skip_render_check=True)
        o, _ = env.reset()
        dim = o.shape
        self.assertEqual(env.action_space.n, 6)
        self.assertEqual(env.action_masks().dtype, np.bool_)
        for _ in range(5):
            o, _ = env.reset()
            self.assertEqual(dim, o.shape)

    def test_reset_restores_inventory_events_tools_and_fingerprint(self):
        env = AssemblyEnv('software_test')
        env.reset()
        initial = env.state.fingerprint()
        for _ in range(5):
            info, _ = play(env)
            self.assertEqual(info['screws_completed'], 2)
            self.assertEqual(env.state.inventory['TEST_H4'], 0)
            env.reset()
            self.assertEqual(initial, env.state.fingerprint())
            self.assertEqual(env.state.inventory['TEST_H4'], 2)
            self.assertFalse(env.state.events)

    def test_dependencies_busy_robot_and_duplicate_start_masked(self):
        env = AssemblyEnv('software_test')
        env.reset()
        np.testing.assert_array_equal(env.action_masks(), [1, 1, 0, 0, 0, 0])
        env.step(0)
        np.testing.assert_array_equal(env.action_masks(), [0, 0, 0, 0, 0, 1])
        env.step(5)
        self.assertTrue(env.action_masks()[1])
        self.assertTrue(env.action_masks()[3])
        self.assertFalse(env.action_masks()[2])

    def test_masks_are_pure(self):
        env = AssemblyEnv('software_test')
        env.reset()
        before = env.state.fingerprint()
        for _ in range(100):
            env.action_masks()
        self.assertEqual(before, env.state.fingerprint())

    def test_atomic_dispatch_rejects_stale_state(self):
        env = AssemblyEnv('software_test')
        env.reset()
        version = env.state.version
        self.assertTrue(env.backend.dispatch(0, env.state, version)[0])
        self.assertFalse(env.backend.dispatch(1, env.state, version)[0])
        self.assertEqual(len(env.state.events), 1)

    def test_central_resource_exclusion_and_release(self):
        config = load_scenario('software_test')
        config['resources'].append('Central_Assembly_Zone')
        for action in config['actions']:
            if action['kind'] != 'wait':
                action['reserved_resources'].append('Central_Assembly_Zone')
        env = AssemblyEnv(config)
        env.reset()
        env.step(1)
        env.step(5)
        env.step(2)
        self.assertFalse(env.action_masks()[0])
        env.step(5)
        self.assertTrue(env.action_masks()[0])

    def test_wait_cannot_create_choice_or_infinite_loop(self):
        env = AssemblyEnv('software_test')
        env.reset()
        self.assertFalse(env.action_masks()[5])
        _, r, terminal, truncated, info = env.step(5)
        self.assertTrue(terminal)
        self.assertFalse(truncated)
        self.assertEqual(info['termination_reason'], 'INVALID_ACTION')
        self.assertIsNone(info['modeled_makespan_s'])
        self.assertLess(r, -1)
        self.assertEqual(len(env.action_events), 0)

    def test_deadlock_no_future_event(self):
        config = load_scenario('software_test')
        config['tasks'].insert(0, {'task_id': 'GATE', 'predecessors': [], 'kind': 'gate'})
        config['tasks'][1]['predecessors'] = ['GATE']
        config['tasks'][2]['predecessors'] = ['GATE']
        env = AssemblyEnv(config)
        _, info = env.reset()
        self.assertFalse(env.action_masks().any())
        _, _, terminal, _, info = env.step(0)
        self.assertTrue(terminal)
        self.assertEqual(info['termination_reason'], 'DEADLOCK')
        self.assertIsNone(info['modeled_makespan_s'])

    def test_unknown_gates_and_task_dag_preserved(self):
        production = load_scenario('assembly_v1')
        graph = TaskGraph(production['tasks'])
        self.assertIn('M5_INTERFACE_GATE', graph.tasks['M6']['predecessors'])
        self.assertIn('M6_INTERFACE_GATE', graph.tasks['M7']['predecessors'])
        self.assertEqual(len(production['actions']), 23)
        self.assertEqual(len(production['required_screws']), 26)
        self.assertEqual(len(set(production['required_screws'])), 26)
        self.assertEqual([a['action_id'] for a in production['actions'] if a['task_id'] == 'OUTPUT'], [20, 21])
        self.assertEqual(production['actions'][21]['after_actions'], [20])
        with self.assertRaises(ReadinessError):
            AssemblyEnv('assembly_v1', allow_provisional_model=True)
        with self.assertRaises(ValueError):
            TaskGraph([{'task_id': 'A', 'predecessors': ['B']}, {'task_id': 'B', 'predecessors': ['A']}])

    def test_missing_duration_and_action_never_zero_cost(self):
        for value in [None, 0, -1, float('nan')]:
            config = load_scenario('software_test')
            config['actions'][0]['duration_model']['duration_s'] = value
            with self.assertRaises((ReadinessError, ValueError)):
                AssemblyEnv(config)
        config = load_scenario('software_test')
        config['actions'][0]['verification_status'] = 'NOT_IMPLEMENTED'
        with self.assertRaises(ReadinessError):
            AssemblyEnv(config)

    def test_26_screw_unique_count_and_boolean_tamper_not_completion(self):
        config = load_scenario('software_test')
        config['required_screws'] = [f'TEST_{i}' for i in range(26)]
        config['actions'][3]['screws'] = list(config['required_screws'])
        config['actions'][3]['inventory_consumption'] = {'TEST_H4': 26}
        config['initial_inventory']['TEST_H4'] = 26
        env = AssemblyEnv(config)
        env.reset()
        for tid in env.state.task_status:
            env.state.task_status[tid] = 'COMPLETED'
        self.assertFalse(env.state.product_complete(config))
        info, _ = play(env)
        self.assertEqual(info['screws_completed'], 26)
        self.assertEqual(info['tasks_completed'], 5)
        with self.assertRaises(RuntimeError):
            env.step(3)
        self.assertEqual(len(env.state.completed_screws), 26)

    def test_timeout_retains_final_observation_and_legal_mask(self):
        env = AssemblyEnv('software_test', max_steps=1)
        env.reset()
        obs, _, terminal, truncated, info = env.step(0)
        self.assertFalse(terminal)
        self.assertTrue(truncated)
        self.assertEqual(info['termination_reason'], 'STEP_LIMIT')
        self.assertTrue(env.action_masks()[5])
        self.assertEqual(obs.shape, env.observation_space.shape)
        self.assertIsNone(info['modeled_makespan_s'])
        self.assertIsNone(env.action_events[0]['end_process_s'])
        self.assertEqual(env.action_events[0]['execution_status'], 'STARTED')

    def test_resource_usage_includes_elapsed_running_work(self):
        env = AssemblyEnv('software_test')
        env.reset()
        for aid in [1, 5, 2, 0, 5]:
            env.step(aid)
        self.assertEqual(env.state.time, 7.0)
        self.assertEqual(env.metrics()['robot_active_s']['TEST_R2'], 2.0)
        self.assertEqual(env.metrics()['robot_wait_s']['TEST_R2'], 5.0)
        self.assertIsNone(next(e for e in env.action_events if e['action_id'] == 2)['end_process_s'])

    def test_production_initial_categories_match_captured_reset(self):
        snapshot = json.loads((Path(__file__).resolve().parents[1] / 'data/reset_initial_fingerprint.json').read_text(encoding='utf-8'))
        production = load_scenario('assembly_v1')
        self.assertEqual(validate_initial_mapping(production, snapshot), [])
        self.assertEqual(production['initial_tool_modes']['RA3'], 'H3')
        self.assertFalse(production['initial_state_mapping']['tool_mapping']['RA3']['physical_lock_verified'])
        state = StateStore.initial(production)
        self.assertEqual(state.tool_modes['RA3'], 'H3')
        self.assertTrue(all(value == 'HOME' for value in state.robot_positions.values()))
        self.assertEqual(state.inventory, {'H3': 4, 'H4': 20, 'H5': 2})
        wrong = copy.deepcopy(production)
        wrong['initial_tool_modes']['RA3'] = 'H4'
        self.assertTrue(validate_initial_mapping(wrong, snapshot))
        self.assertEqual(AssemblyEnv('software_test').schema_hash,
                         '085ab147504258ccce42d6e69f786666f1d823c35d0dc83818b0eeecc55fefb9')

    def test_schema_changes_when_time_or_action_meaning_changes(self):
        original = AssemblyEnv('software_test')
        config = load_scenario('software_test')
        config['actions'][0]['duration_model']['duration_s'] = 2.5
        self.assertNotEqual(original.schema_hash, AssemblyEnv(config).schema_hash)
        config = load_scenario('software_test')
        config['actions'][0]['name'] = 'CHANGED_MEANING'
        self.assertNotEqual(original.schema_hash, AssemblyEnv(config).schema_hash)

    def test_output_children_complete_one_parent_without_duplicate_time(self):
        config = load_scenario('software_test')
        child = copy.deepcopy(config['actions'][4])
        child.update(action_id=5, name='E_CONVEY', after_actions=[4])
        child['duration_model']['duration_s'] = 2.0
        config['actions'][-1]['action_id'] = 6
        config['actions'].insert(5, child)
        config['required_action_ids'].append(5)
        env = AssemblyEnv(config)
        env.reset()
        while env.state.action_status[4] != 'RUNNING':
            aid = int(np.flatnonzero(env.action_masks())[0])
            env.step(aid)
        env.step(6)
        self.assertIn(4, env.state.completion_evidence)
        self.assertNotIn('E', env.state.task_evidence)
        self.assertEqual(env.state.time, 16.0)
        self.assertFalse(env.metrics()['success'])
        env.step(5)
        _, _, terminal, _, info = env.step(6)
        self.assertTrue(terminal)
        self.assertTrue(info['success'])
        self.assertEqual(info['tasks_completed'], 5)
        self.assertEqual(info['modeled_makespan_s'], 18.0)
        self.assertEqual(env.state.task_evidence['E']['completed_action_ids'], [4, 5])


if __name__ == '__main__':
    unittest.main()
