"""Frozen-checkpoint paired evaluation; explicit invocation only."""
from common import *
import subprocess,time
import numpy as np
from scipy.stats import t

def evaluate(root,checkpoint,split='dev',replica=1):
 root=Path(root);root.mkdir(parents=True,exist_ok=False);rows=[]
 count=sum(r['split']==split for r in csv.DictReader((B/'seed_schedule.csv').open()))
 began=time.monotonic()
 for group in CONFIG['evaluation']['groups']:
  jobs=[]
  for i in range(count):
   out=root/(group+'_%02d'%(i+1));cmd=[str(PROJECT/'scripts/run_training_episode.sh'),'--evaluation-entry',str(B/'entry.py'),'--output',str(out),'--group',group,'--ssm','--split',split,'--seed-index',str(i),'--replica',str(replica),'--checkpoint',str(checkpoint)]
   log=(root/(out.name+'.console.log')).open('w');jobs.append((subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT),log,out,i))
  failures=[]
  for process,log,out,i in jobs:
   code=process.wait();log.close()
   if code:failures.append(str(out));continue
   row=json.loads((out/'episode.json').read_text());row['seed_index']=i+1;row['episode_path']=str(out);rows.append(row)
   if row['collisions'] or row['teleports']:failures.append(str(out))
  write(root/'PROGRESS.json',dict(completed=len(rows),expected=count*len(CONFIG['evaluation']['groups']),group=group,wall_seconds=time.monotonic()-began))
  if failures:raise RuntimeError('Evaluation process or safety stop: '+repr(failures))
 write(root/'episodes.json',rows)
 metrics=['TT','delay','fuel_L_per_100km','co2_g_per_km','ttc_original_directed_le3'];paired=[]
 for group in CONFIG['evaluation']['groups']:
  for baseline in ['A30','A40']:
   for metric in metrics:
    pairs=[(next(r for r in rows if r['group']==group and r['seed_index']==i),next(r for r in rows if r['group']==baseline and r['seed_index']==i)) for i in range(1,count+1)]
    valid=all(a['complete'] and b['complete'] and metric in a and metric in b for a,b in pairs)
    values=[a[metric]-b[metric] for a,b in pairs] if valid else [];n=len(values);mean=float(np.mean(values)) if n else None;half=float(t.ppf(.975,n-1)*np.std(values,ddof=1)/np.sqrt(n)) if n>1 else None
    paired.append(dict(group=group,baseline=baseline,metric=metric,n=n,mean=mean,lower=None if half is None else mean-half,upper=None if half is None else mean+half,status='[已验证] 开发证据；未做多重比较校正' if split=='dev' else 'frozen test'))
 csvwrite(root/'paired_intervals.csv',paired)
 gates=[]
 for group in CONFIG['evaluation']['groups']:
  own=[r for r in rows if r['group']==group]
  for baseline in ['A30','A40']:
   ps=[r for r in paired if r['group']==group and r['baseline']==baseline]
   means_lower=len(ps)==5 and all(r['n']==count and r['mean'] is not None and r['mean']<0 for r in ps)
   tt=next(r for r in ps if r['metric']=='TT');safe=all(r['complete'] and r['collisions']==0 and r['teleports']==0 for r in own)
   gates.append(dict(group=group,baseline=baseline,complete_and_safe=safe,five_means_lower=means_lower,tt_ci_upper_below_zero=tt['upper'] is not None and tt['upper']<0,passed=safe and means_lower and tt['upper'] is not None and tt['upper']<0))
 csvwrite(root/'gates.csv',gates)
 write(root/'STATUS.json',dict(stage='complete',episodes=len(rows),wall_seconds=time.monotonic()-began));print('EVALUATION_COMPLETE',str(root),flush=True)
 return paired
if __name__=='__main__':evaluate(sys.argv[1],sys.argv[2],sys.argv[3] if len(sys.argv)>3 else 'dev')
