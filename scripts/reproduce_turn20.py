#!/usr/bin/env python3
"""Frozen evaluation orchestration. Never trains or rewrites reference results."""
import argparse,concurrent.futures as F,csv,json,os,subprocess,time
from pathlib import Path
R=Path(__file__).resolve().parents[1]
def main():
 p=argparse.ArgumentParser();p.add_argument('--profile',choices=['smoke','full'],default='smoke');p.add_argument('--workers',type=int,default=2);p.add_argument('--output',required=True);a=p.parse_args()
 out=Path(a.output).resolve();out.mkdir(parents=True,exist_ok=False)
 tasks=[(s,i,g,r) for s in ['turn'] for i in range(10 if a.profile=='full' else 1) for g in ['A30','A40','B','D'] for r in ([1,2,3] if g in ['B','D'] and a.profile=='full' else [1])]
 if a.profile=='smoke':tasks=[x for x in tasks if x[2] in ['A30','D']]
 began=time.monotonic();results=[]
 def run(task):
  sc,seed,group,rep=task;d=out/('%s_seed%02d_%s_rep%d'%(sc,seed+1,group,rep))
  cmd=[str(R/'scripts/run_episode.sh'),'--output',str(d),'--demand',str(R/'demands/turn20'/('turn_seed%02d.csv'%(seed+1))),'--scenario',sc,'--seed-index',str(seed),'--replica',str(rep),'--group',group,'--end','720']
  if group in ['B','D']:cmd+=['--checkpoint',str(R/'checkpoints'/('replica_%d'%rep)/'R80.pkl')]
  with out.joinpath(d.name+'.log').open('x') as f:subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,check=True)
  e=json.loads((d/'episode.json').read_text());assert e['complete'] and e['arrived']==70 and e['collisions']==e['teleports']==0;e['path']=str(d);return e
 with F.ThreadPoolExecutor(max_workers=a.workers) as pool:
  pending={pool.submit(run,t):t for t in tasks[:a.workers]};remaining=iter(tasks[a.workers:])
  try:
   while pending:
    done,_=F.wait(pending,return_when=F.FIRST_COMPLETED)
    values=[f.result() for f in done]
    for f,e in zip(done,values):
     pending.pop(f);results.append(e);(out/'RESULTS.json').write_text(json.dumps(results,indent=2)+'\n');print('COMPLETE',len(results),'/',len(tasks),e['scenario'],e['group'],e['TT'],flush=True)
     try:t=next(remaining)
     except StopIteration:continue
     pending[pool.submit(run,t)]=t
  except BaseException:
   for f in pending:f.cancel()
   (out/'FAILED.json').write_text(json.dumps(dict(completed=len(results),note='Failed and running outputs retained. No new work admitted.')));raise
 (out/'STATUS.json').write_text(json.dumps(dict(stage='complete',completed=len(results),wall_seconds=time.monotonic()-began),indent=2)+'\n')
 subprocess.run([os.sys.executable,str(R/'scripts/compare_reference.py'),'--run',str(out),'--reference',str(R/'results/turn20/RESULTS.json')],check=True)
if __name__=='__main__':main()
