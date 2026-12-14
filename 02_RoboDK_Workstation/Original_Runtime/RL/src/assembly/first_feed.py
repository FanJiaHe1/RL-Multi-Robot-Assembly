"""State-preserving FIRST presentation only. No stock teleport or fake pickup."""
from contextlib import contextmanager
import importlib
import json
import math
from pathlib import Path
import sys

from src.backends.robodk_backend import DispatchRejected, compare_snapshots

FIRST_FEEDS = {15: 'SUPPLY_A', 16: 'SUPPLY_B', 17: 'SUPPLY_H3', 18: 'SUPPLY_H4', 19: 'SUPPLY_H5'}


@contextmanager
def copied_helpers(backend):
    """Import only integrity-checked helpers from the work copy, never the source."""
    backend.verify_integrity()
    directory = backend.project / 'scripts'
    names = ('repair_common', 'collision_validator', 'scoped_collision_map')
    for name in names:
        existing = sys.modules.get(name)
        if existing and Path(existing.__file__).resolve().parent != directory.resolve():
            raise DispatchRejected('Helper module belongs to another station: ' + name)
    previous = list(sys.path)
    try:
        sys.path.insert(0, str(directory))
        common = importlib.import_module('repair_common')
        validator = importlib.import_module('collision_validator')
        scopes = importlib.import_module('scoped_collision_map')
        yield common, validator, scopes
    finally:
        sys.path[:] = previous


def run_first_feed(backend, action_id):
    if action_id not in FIRST_FEEDS:
        raise DispatchRejected('No first-presentation adapter for this action')
    backend._assert_owner()
    if backend.latch_file.exists():
        raise DispatchRejected('Executor error latch requires explicit reset')
    expected = json.loads((backend.root / 'data/reset_initial_fingerprint.json').read_text(encoding='utf-8'))
    differences = compare_snapshots(expected, backend.snapshot())
    if differences:
        raise DispatchRejected('First presentation requires the exact validated initial scene: ' + str(differences[:5]))
    with copied_helpers(backend) as (c, v, scopes):
        r = backend.link
        if r.RunMode() != c.RUNMODE_SIMULATE:
            raise DispatchRejected('Only offline simulation is permitted')
        if action_id in (15, 16):
            axis_name = 'Conveyor_A_Infeed' if action_id == 15 else 'Conveyor_B_Infeed'
            stock = sorted((p for p in c.read('Infeed_Allocation.json') if p['conveyor'] == axis_name),
                           key=lambda p: p['pick_axis_mm'])
            carried = [c.item(r, p['name']) for p in stock]
            target, direction = stock[0]['pick_axis_mm'], [-1, 0, 0] if action_id == 15 else [1, 0, 0]
            first_name = stock[0]['name']
            expected_endpoint = stock[0]['pick_center_world'][:2]
        else:
            bit = action_id - 14
            spec = next(p for p in c.read('Screw_Infeed_Configuration.json')['tracks'] if p['bit_mm'] == bit)
            axis_name, target, direction = spec['axis'], spec['first_index_mm'], [0, 1, 0]
            carried = [c.item(r, n) for n in spec['screws']]
            first_name, expected_endpoint = spec['screws'][0], spec['first_pick_xyz'][:2]
        axis = c.item(r, axis_name)
        original = axis.Joints().list()
        if original != [0.]:
            raise DispatchRejected('Only the first index from zero has been implemented')
        before = {o.Name(): {'pose': o.PoseAbs().rows, 'parent': o.Parent().Name()} for o in carried}
        # Sample workspace bounds and use the existing complete relative-motion
        # collision validator. Samples are not counted as executed robot motion.
        try:
            for i in range(math.ceil(target / 5) + 1):
                q = min(i * 5, target)
                axis.setJoints([q]); r.Update()
                bad = v.bounds(r, [axis, *carried])
                if bad:
                    raise DispatchRejected('Feed exceeds workspace: ' + str(bad))
        finally:
            axis.setJoints(original)
        with scopes.ScopedCollisionMap(r, [axis_name], 'RL_First_' + FIRST_FEEDS[action_id]):
            try:
                rc = axis.MoveJ_Test(original, [target], 5)
            finally:
                axis.setJoints(original)
            if rc != 0:
                raise DispatchRejected('Feed collision/kinematic test failed: ' + str(rc))
            if action_id in (15, 16):
                axis.setSpeedJoints(100)  # Existing source conveyor program setting.
            axis.MoveJ([target])
        r.Update()
        collisions = v.contacts(r)
        if collisions:
            raise DispatchRejected('Feed endpoint collision: ' + str(collisions))
        shift = c.transl(*(target * x for x in direction))
        for o in carried:
            prior = before[o.Name()]
            if o.Parent().Name() != prior['parent'] or compare_snapshots((shift * c.Mat(prior['pose'])).rows, o.PoseAbs().rows):
                raise DispatchRejected('Stock rigid-follow or parent mismatch: ' + o.Name())
        first = c.item(r, first_name)
        if action_id in (15, 16):
            bounds = first.setParam('BoundingBox')
            endpoint = [(bounds['min'][i] + bounds['max'][i]) / 2 for i in (0, 1)]
        else:
            endpoint = first.PoseAbs().Pos()[:2]
        if compare_snapshots(expected_endpoint, endpoint, tolerance=.001):
            raise DispatchRejected('Wrong first pick position: ' + str(endpoint))
        return {'status': 'PASS', 'action_id': action_id, 'action': FIRST_FEEDS[action_id],
                'scope': 'FIRST_PRESENTATION_ONLY_NO_HANDOFF', 'state_preserved_until_explicit_reset': True,
                'axis': axis_name, 'end_mm': axis.Joints().list(), 'first_part': first_name,
                'first_pick_xy': endpoint, 'stock_count': len(carried), 'collisions': collisions,
                'stock_consumed': 0, 'product_complete': False, 'complete_macro_duration_s': None,
                'limitation': 'Subsequent index and RA pickup/acknowledgement remain unimplemented.'}
