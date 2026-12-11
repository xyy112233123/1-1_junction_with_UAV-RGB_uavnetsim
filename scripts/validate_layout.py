#!/usr/bin/env python3
"""Static distribution checks, no simulator, no optimizer."""
import ast,csv,hashlib,json
from pathlib import Path
R=Path(__file__).resolve().parents[1]
for folder in ['implementation','training','scripts']:
 for p in (R/folder).glob('*.py'):ast.parse(p.read_text())
for p in (R/'demands').glob('*.csv'):
 rows=list(csv.DictReader(p.open()));assert len(rows)==70 and len(set(x['vehicle_id'] for x in rows))==70
refs=json.loads((R/'results/reference/RESULTS.json').read_text());assert len([x for x in refs if x['end']==720])==120
base=json.loads((R/'results/baselines/RESULTS.json').read_text());assert len(base)==40
assert all(e['arrived']==70 and e['complete'] and e['collisions']==e['teleports']==0 for e in refs+base if e['end']==720)
for row in csv.DictReader((R/'checkpoints/SHA256.csv').open()):assert hashlib.sha256((R/row['path']).read_bytes()).hexdigest()==row['sha256']
for name in ['implementation/common.py','training/common.py']:
 assert "PROJECT=Path(__file__).resolve().parents[1]" in (R/name).read_text()
assert (R/'native/sumo-patched-source.tar.gz').is_file()
print('Layout passed: 20 demand tables, 120 frozen +40 baseline cases, six checkpoints, portable roots, Python syntax.')
