"""Evaluation only. No train/update command or checkpoint writer."""
import argparse,traceback
from common import *
import numpy as np

def main():
 p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--demand',required=True);p.add_argument('--scenario',choices=['straight','turn'],required=True);p.add_argument('--seed-index',type=int,required=True);p.add_argument('--replica',type=int,default=1);p.add_argument('--checkpoint');p.add_argument('--group',choices=['A30','A40','B','D'],required=True);p.add_argument('--delay-ticks',type=int,choices=[0,3],default=3);p.add_argument('--end',type=int,default=720);a=p.parse_args()
 rows=list(csv.DictReader(Path(a.demand).open()));assert len(rows)==70 and len(set(x['vehicle_id'] for x in rows))==70
 seeds_rows=[r for r in csv.DictReader((B/'seed_schedule.csv').open()) if r['split']=='dev'];r=seeds_rows[a.seed_index];seeds={k:int(r[k]) for k in ['sumo','lane','tl_action','cav_action','radio']}
 for v in seeds.values():assert not any(start<=v<=start+19 for start in [122000001,122100001,122200001,122300001,122400001]),'sealed seed'
 assets=B/('assets_straight' if a.scenario=='straight' else 'assets_01');pol=None;before=None;ep=None
 from network_episode import Episode
 try:
  if a.group in ['B','D']:
   assert a.checkpoint
   from policy import Policies
   pol=Policies(128010000+a.replica,seeds['tl_action'],seeds['cav_action']);pol.restore(a.checkpoint);pol.rng={'TL':np.random.RandomState(seeds['tl_action']),'CAV':np.random.RandomState(seeds['cav_action'])};before=pol.full_state()
  ep=Episode(a.output,seeds,rows,pol,a.delay_ticks,a.group,a.end,assets=assets);result=ep.run()
  from provenance import manifest
  write(Path(a.output)/'RUNTIME_MANIFEST.json',manifest())
  result.update(scenario=a.scenario,seed_index=a.seed_index,replica=a.replica,checkpoint=a.checkpoint,checkpoint_sha=sha(a.checkpoint) if a.checkpoint else None,demand_path=str(Path(a.demand).resolve()),demand_sha=sha(a.demand),network_sha=sha(assets/'network.net.xml'),frozen_variables_unchanged=True)
  if pol:
   after=pol.full_state();assert all(np.array_equal(before[n]['variables'][k],after[n]['variables'][k]) for n in before for k in before[n]['variables']),'weights or Adam state changed'
  write(Path(a.output)/'episode.json',result);print('EPISODE_COMPLETE '+json.dumps(result),flush=True)
 except Exception as exc:
  if Path(a.output).exists():write(Path(a.output)/'FAILURE.json',dict(error=str(exc),traceback=traceback.format_exc(),tick=getattr(ep,'tick',None)))
  raise
 finally:
  if ep:ep.abort()
  if pol:pol.close()
if __name__=='__main__':main()
