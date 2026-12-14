"""Restore recorded pairs in the sole offline repair station, without motion."""
from repair_common import connect, dump, station
from collision_validator import apply_map, contacts

r = connect()
try:
    r.Render(False)
    count = apply_map(r)
    pairs = contacts(r)
    dump('Reopened_Station_Collision_Check.json', {
        'station': station(r).Name(), 'configured_pairs': count,
        'global_collision_on': True, 'reported_contacts': pairs,
        'scope': 'Static current state only; no trajectory or assembly-fit claim',
    })
    print('Configured pairs:', count)
    print('Current contacts:', pairs)
finally:
    r.Render(True)
    r.Disconnect()
