"""Rebuild the task-book routes independently and compare every fake moveL waypoint."""

from pathlib import Path
from collections import Counter
from hashlib import sha256
import math
import json
root = Path(__file__).resolve().parent / 'source'
data = root / '审核证据/YZ'

def load(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))

def reference(batch, seq):
    o = (0, 0)
    y = (13, 0)
    z = (0, 13)
    p = (10, 0)
    q = (10, 10)
    if seq == 1:
        return None
    if batch == 'A':
        if seq in (2, 3):
            return ([y, o], [(5, 0.1 if seq == 2 else 0.05)] * 2, False, False)
        if seq <= 15:
            v, a = ((5, 0.1), (15, 0.4), (30, 1), (50, 1.8))[(seq - 4) // 3]
            return ([y, o], [(v, a)] * 2, False, False)
        if seq <= 18:
            return ([z, o], [(30, 1)] * 2, False, False)
        if seq <= 20:
            return ([p, o, p, o], [(30, 1)] * 4, False, False)
        if seq <= 38:
            points = ([(7, 0), (11.95, 4.95)], [p, q], [p, (2.93, 7.07)])[(seq - 21) // 6]
            band = ((15, 0.4), (30, 1))[(seq - 21) // 3 % 2]
            return (points, [band] * 2, False, True)
        if seq <= 40:
            return ([p, q], [(30, 1)] * 2, True, True)
        return ([p, q, p, o], [(5, 0.1), (15, 0.4), (30, 1), (30, 1)], False, False)
    if seq <= 4:
        return ([y, o], [(30, 1)] * 2, False, False)
    return ([p, q], [(30, 1)] * 2, False, True)

def expand(batch, scale, o):
    for i in range(1, (44 if batch == 'A' else 7) + 1):
        trial = f'{batch}{i:02}'
        spec = reference(batch, i)
        if spec is None:
            continue
        points, bands, arc, reset = spec
        factor = 1 if batch == 'A' and i in (2, 3) else scale
        main = []
        for j, ((y, z), (v, a)) in enumerate(zip(points, bands)):
            main.append([o[0], o[1] + factor * y / 1000, o[2] + factor * z / 1000, *o[3:], v / 1000, a, 0.002 if arc and j == 0 else 0.0])
        yield (trial, 'main', main)
        if reset:
            yield (trial, 'reset', [list(o) + [0.005, 0.1, 0.0]])

def check(expected, rows, with_id):
    assert len(expected) == len(rows)
    for (trial, phase, commands), row in zip(expected, rows):
        assert row['async_'] is True
        if with_id:
            assert (trial, phase) == (row['trial_id'], row['phase'])
        assert len(commands) == len(row['command'])
        for a, b in zip(commands, row['command']):
            assert len(b) == len(a) == 9 and all((math.isclose(x, y, abs_tol=1e-12, rel_tol=0) for x, y in zip(a, b))), (a, b)
    return dict(Counter((p for _, p, _ in expected)))
stats = {}
for case in load(data / 'actual_72_commands_both_scales.json'):
    expected = [s for b in 'AB' for s in expand(b, case['scale'], case['origin'])]
    stats[str(case['scale'])] = check(expected, case['actual_commands'], True)
for case in load(data / '流程/full_YZ_A_B_receipt.json'):
    b = case['batch']
    expected = list(expand(b, case['summary']['plan']['scale'], case['summary']['origin']))
    stats['full_flow_' + b] = check(expected, case['actual_commands'], False)
print(json.dumps(stats, indent=2))
