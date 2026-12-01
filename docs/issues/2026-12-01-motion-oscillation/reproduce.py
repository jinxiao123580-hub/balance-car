"""Read-only checks for the selected telemetry; Python standard library only."""
from pathlib import Path
import csv
import hashlib
import json

ROOT = Path(__file__).resolve().parent
manifest = json.loads((ROOT / 'manifest.json').read_text(encoding='utf-8'))
for name, digest in manifest['data_sha256'].items():
    assert hashlib.sha256((ROOT / 'data' / name).read_bytes()).hexdigest() == digest, name
for name, digest in manifest['source_sha256'].items():
    assert hashlib.sha256((ROOT / 'control-snapshot' / name).read_bytes()).hexdigest() == digest, name

with (ROOT / 'data/run4-full.csv').open(encoding='utf-8', newline='') as stream:
    rows = list(csv.DictReader(stream))
with (ROOT / 'data/run4-fast.csv').open(encoding='utf-8', newline='') as stream:
    fast = list(csv.DictReader(stream))
assert len(rows) == 458 and len(fast) == 1835
assert all(int(b['ms']) > int(a['ms']) for a, b in zip(rows, rows[1:]))
assert all(x['positionSourceMode'] == '1' for x in rows)
assert all(x['speed1000'] == x['raw1000'] for x in rows)
print('PASS: hashes, boot separation, encoder1 selection and single-filter speed identity')

for start, end in [(70, 86), (87, 101), (146, 156), (157, 172)]:
    group = [x for x in rows if start <= int(x['ms']) / 1000 < end + 1]
    pos = [int(x['pos100']) / 1080 for x in group]
    speed = [int(x['speed1000']) / 540 for x in group]
    print(f'{start}-{end}s: position p2p={max(pos)-min(pos):.3f} displayed mm; '
          f'velocity={min(speed):.2f}..{max(speed):.2f} displayed mm/s')

group = [x for x in rows if 157 <= int(x['ms']) / 1000 < 173]
reference_delta = (int(group[-1]['jogTarget100']) - int(group[0]['jogTarget100'])) / 1080
net = (int(group[-1]['pos100']) - int(group[0]['pos100'])) / 1080
assert abs(reference_delta - 49.62) < .01 and abs(net + .278) < .001
print(f'Move: reference advance={reference_delta:.3f}, encoder net={net:.3f} displayed mm')
print('NOTE: this checks telemetry arithmetic, not physical distance or vehicle stability.')
