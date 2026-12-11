"""Local provenance builder; never starts simulation or training."""
from pathlib import Path
import shutil,json,csv,hashlib,gzip,subprocess,tarfile
R=Path(__file__).resolve().parents[1]; P=Path('/ssd/xyy/for_sumo'); O=P/'outputs/cav_ppo'; S=O/'cotv_r80_real_rgb_uavnetsim_20261210_01'; T=O/'cotv_2lane70_joint_resume_r80_20261210_01'; N=O/'three_in_two_out_exp_20261206_05/ssm_fix_01'
records=[]
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1048576),b''):h.update(b)
 return h.hexdigest()
def copy(a,b):
 b=R/b;b.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(a,b);records.append(dict(original_path=str(a),repository_path=str(b.relative_to(R)),sha256=sha(a)))
def tree(a,b):
 for p in sorted(a.rglob('*')):
  rel=p.relative_to(a)
  if p.is_file() and not any(x in ['.git','__pycache__','.pytest_cache','tshub.egg-info','.github'] for x in rel.parts) and p.suffix not in ['.pyc','.pyo']:
   if a.name=='TransSimHub' and rel.parts[0] in ['examples','docs','test','benchmark']:continue
   copy(p,Path(b)/rel)
tree(S/'implementation','implementation');tree(S/'demands','demands');tree(T/'implementation','training')
for rep in [1,2,3]:
 copy(T/('replica_%d/R80.pkl'%rep),'checkpoints/replica_%d/R80.pkl'%rep)
 copy(O/('cotv_2lane70_joint_training_20261209_01/replica_%d/R0.pkl'%rep),'checkpoints/replica_%d/R0.pkl'%rep)
for name in ['REPORT.md','PROTOCOL.md','RESULTS.json','five_metrics_summary.csv','paired_intervals.csv','development_gates.csv','radio_summary.csv','episodes.csv','episode_wall_seconds.csv','observation_qualification.csv','observation_qualification.json','STATIC_TESTS.json','INTEGRATION_GATE.json','input_manifest.csv','PACKAGE_SHA256.csv','INPUT_SHA_RECHECK.csv']:
 copy(S/name,'results/reference/'+name)
for tag,src in [('fixed30ms',O/'cotv_r80_real_rgb_30ms_20261210_01/identity_fix_01/identity_fix_02'),('baselines',O/'cotv_r80_uav_integration_20261210_01/execution_01')]:
 rows=json.loads((src/'RESULTS.json').read_text());rows=[x for x in rows if x['end']==720 and (tag!='baselines' or x['group'] in ['A30','A40'])]
 out=R/'results'/tag;out.mkdir(parents=True,exist_ok=True);(out/'RESULTS.json').write_text(json.dumps(rows,indent=2)+'\n')
 for e in rows:
  d=Path(e['path']);dest=Path('results')/tag/'episodes'/d.name
  for name in ['episode.json','tripinfo.xml','ssm.xml','actions.jsonl','RUNTIME_MANIFEST.json']:
   if (d/name).exists():
    if name.endswith('.jsonl'):
     target=R/dest/(name+'.gz');target.parent.mkdir(parents=True,exist_ok=True)
     with (d/name).open('rb') as a,gzip.open(str(target),'wb') as b:shutil.copyfileobj(a,b)
    else:copy(d/name,dest/name)
for d in sorted((S/'uavnetsim').iterdir()):
 if not d.is_dir():continue
 dest=Path('results/reference/episodes')/d.name
 for name in ['episode.json','tripinfo.xml','ssm.xml','RUNTIME_MANIFEST.json','radio_summary.json','RADIO_RUNTIME.json','TIMING_AUTH_AUDIT.json','routes.xml']:
  if (d/name).exists():copy(d/name,dest/name)
 for name in ['actions.jsonl','messages.jsonl','radio_events.jsonl','radio_results.jsonl','radio_submissions.jsonl']:
  if (d/name).exists():
   target=R/dest/(name+'.gz');target.parent.mkdir(parents=True,exist_ok=True)
   with (d/name).open('rb') as a,gzip.open(str(target),'wb') as b:shutil.copyfileobj(a,b)
 for name in ['execution.jsonl.gz']:
  if (d/name).exists():copy(d/name,dest/name)
 if d.name in ['straight_seed01_D_rep1','turn_seed01_D_rep1']:
  for p in sorted((d/'rgb').glob('rgb_*.png'))[60:63]:copy(p,Path('docs/sample_rgb')/(d.name+'_'+p.name))
  for name in ['RUNTIME_MANIFEST.json']:
   if (d/'rgb'/name).exists():copy(d/'rgb'/name,dest/('rgb_'+name))
for name in ['native_manifest.json','ssm_fix.patch','MSDevice_SSM.fixed.cpp','MSDevice_SSM.original.cpp','MSDevice_SSM.original.h','build_native.sh','native_function_tests.csv','computations_unchanged.json']:
 copy(N/name,'native/'+name)
for name in ['LICENSE','NOTICE.md','AUTHORS']:
 copy(N/'sumo_src'/name,'native/'+name)
copy(P/'CoTV/LICENSE','licenses/CoTV-MIT.txt')
# Original Flow license, if present.
for p in [P/'CoTV/flow/LICENSE',P/'CoTV/flow/LICENSE.md']:
 if p.exists():copy(p,'licenses/Flow-LICENSE.txt');break
native=R/'native/sumo-linux-x86_64.gz'
with (N/'sumo_src/bin/sumo').open('rb') as a,gzip.open(str(native),'wb',compresslevel=6) as b:shutil.copyfileobj(a,b)
# Include exact source archive for corresponding source redistribution and rebuilding.
copy(N/'sumo-v1_18_0.tar.gz','native/sumo-v1_18_0.tar.gz')
for name,python in [('policy',P/'envs/cotv/bin/python'),('render',P/'experiments/tshub_uav_1x1/.venv/bin/python'),('radio',Path('/ssd/xyy/for_uavnetsim/.venv/bin/python'))]:
 out=R/'environment';out.mkdir(exist_ok=True)
 raw=subprocess.check_output([str(python),'-m','pip','freeze'],text=True)
 (out/(name+'-observed-freeze.txt')).write_text(raw)
 meta=subprocess.check_output([str(python),'-c','import sys,platform,importlib_metadata as m;print(sys.version)'] if name=='policy' else [str(python),'-c','import sys;print(sys.version)'],text=True)
 (out/(name+'-python.txt')).write_text(meta)
with (R/'SOURCE_MANIFEST.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=['original_path','repository_path','sha256']);w.writeheader();w.writerows(records)
print('assembled',len(records),'files; native compressed bytes',native.stat().st_size)
