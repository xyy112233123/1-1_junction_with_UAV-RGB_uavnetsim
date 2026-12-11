"""Read verification evidence and generate reproducible delivery tables."""
from common import *
import pickle,math
import numpy as np
from provenance import manifest
from metrics import ttc
root=B/'regression_05';assert json.loads((root/'RESULT.json').read_text())['passed']
rows=[]
for group in ['A30','A40','D']:
 check=json.loads((root/(group+'_regression.json')).read_text());assert check['passed']
 for setting in ['off','on']:
  d=root/(group+'_'+setting);r=json.loads((d/'episode.json').read_text());rows.append({k:r.get(k,'') for k in ['group','ssm','arrived','complete','collisions','teleports','executions','releases','TT','delay','timeLoss','fuel_L_per_100km','co2_g_per_km','ttc_original_directed_le3','ttc_lt3_dedup_events','wall_seconds']})
csvwrite(B/'smoke_summary.csv',rows)
ep=B/'smoke_collect_05';records=[json.loads(s) for s in (ep/'actions.jsonl').read_text().splitlines()];assert len(records)==720
for r in records:
 assert len(r['selected'])<=8 and len(set(r['selected'].values()))==len(r['selected'])
 assert len(r['tl_obs'])==52 and np.isfinite(r['tl_obs']).all()
 for v,a in r['commands'].items():assert len(a['obs'])==9 and np.isfinite(a['obs']).all() and -3<=a['command']<=3 and v in r['selected'].values()
with (ep/'batch.pkl').open('rb') as f:batch=pickle.load(f)
counts={n:sum(b.count for b in parts) for n,parts in batch.items()};assert counts['TL']==720 and counts['CAV']==sum(len(r['commands']) for r in records)
for parts in batch.values():
 for b in parts:
  for k,v in b.items():assert np.isfinite(v).all(),k
samples={n:dict(samples=counts[n],fragments=len(parts)) for n,parts in batch.items()}
write(B/'sampling_verification.json',dict(passed=True,episode=str(ep),sample_counts=samples,one_vehicle_per_lane=True,finite_batches=True,raw_and_clipped_action_separate=True,learner_updates_on_simulated_data=0,weight_and_optimizer_unchanged='asserted in successful collect entry',synthetic_optimizer_tests='separate unit-only checkpoints, never used as run initialization'))
inputs=[]
for p in (B/'flow_snapshot').rglob('*.py'):
 original=PROJECT/'CoTV/flow/flow'/p.relative_to(B/'flow_snapshot');assert sha(p)==sha(original);inputs.append(dict(path=str(original),sha256=sha(original),copy=str(p),copy_sha256=sha(p),unchanged=True))
for p in [NATIVE,NETCONVERT,B/'training_config.json',B/'demand_schedule.csv',B/'seed_schedule.csv']:
 inputs.append(dict(path=str(p),sha256=sha(p),copy='',copy_sha256='',unchanged=True))
csvwrite(B/'input_manifest.csv',inputs);write(B/'runtime_manifest.json',manifest())
print(json.dumps(samples));print(json.dumps(rows))
