import json
from pathlib import Path

p = Path(__file__).resolve().parents[1] / 'vectors' / 'continuous.json'
data = json.loads(p.read_text(encoding='utf-8'))
assert data['params']['samples'] == 1024
assert len(data['steps']) == 30
assert len(data['rng_normal']) >= 32
assert all('prev_u' in x and 'projection_index' in x and 'min_ttc' in x for x in data['steps'])
assert any(x['group_memory'] for x in data['steps'])
assert any(x['obstacles'] for x in data['steps'])
import numpy as np
for case in ('clear', 'obstacle'):
    d = json.loads((p.parent / (case + '.json')).read_text(encoding='utf-8'))
    c = d['cost_components']
    terms = [c[k] for k in ('tracking_cost', 'speed_cost', 'lateral_accel_cost', 'bounds_cost')]
    for k in ('wall_hit_cost', 'obstacle_cost', 'ttc_cost'):
        if k in c: terms.append(c[k])
    assert np.allclose(sum(np.asarray(t) for t in terms), d['stage_costs'], rtol=1e-12, atol=1e-12)
    assert np.allclose(np.sum(d['stage_costs'], axis=1) + np.asarray(d['smoothness']), d['total_costs'], rtol=1e-12, atol=1e-12)
    if 'obstacle_cost' in c:
        assert np.allclose(np.asarray(c['obstacle_near']) + np.asarray(c['obstacle_collision']), c['obstacle_cost'])
b = json.loads((p.parent / 'boundaries.json').read_text(encoding='utf-8'))
assert [x['active'] for x in b['shield_cases']] == [True, False, False]
assert any(x['active'] and x['result'] is not None for x in b['escape_history'])
assert not b['reset_after_shield_off']['active']
print('vector contracts and cost decomposition passed')
