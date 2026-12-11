import argparse,time
from common import *
from engine import *
def main():
 p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--mode',choices=['verify','collect','train'],default='verify');p.add_argument('--authorize-training',action='store_true');p.add_argument('--group',default='A30');p.add_argument('--ssm',action='store_true');p.add_argument('--seed-index',type=int,default=0);p.add_argument('--split',choices=['train','dev','test_F','test_P'],default='train');p.add_argument('--checkpoint');p.add_argument('--rounds',type=int,default=10);p.add_argument('--start-round',type=int,default=1);p.add_argument('--replica',type=int,default=1);p.add_argument('--round-number',type=int,default=1);p.add_argument('--episode-number',type=int,default=1);a=p.parse_args()
 if a.mode=='train':
  if not a.authorize_training:raise RuntimeError('Formal training requires explicit later user authorization; not authorized by implementation verification.')
  from trainer import train
  try:return train(a)
  except Exception as exc:
   import traceback
   out=Path(a.output)
   if out.exists():
    checkpoints=sorted(out.glob('R*.pkl'),key=lambda x:int(x.stem[1:]));write(out/'STATUS.json',dict(stage='failed',error=str(exc),last_checkpoint=str(checkpoints[-1]) if checkpoints else None,traceback=traceback.format_exc()))
   raise
 if a.mode=='collect':
  from trainer import collect
  from policy import Policies
  import pickle
  rows=list(csv.DictReader((B/'seed_schedule.csv').open()));r=next(r for r in rows if r['split']=='train' and int(r['replica'])==a.replica and int(r['round'])==a.round_number and int(r['episode'])==a.episode_number)
  seeds={k:int(r[k]) for k in ['sumo','lane','tl_action','cav_action']};pol=Policies(int(r['init_seed']),seeds['tl_action'],seeds['cav_action'])
  if a.checkpoint:pol.restore(a.checkpoint)
  pol.rng={'TL':np.random.RandomState(seeds['tl_action']),'CAV':np.random.RandomState(seeds['cav_action'])}
  before=pol.full_state();chunks,result=collect(a.output,seeds,pol)
  with (Path(a.output)/'batch.pkl').open('xb') as f:pickle.dump(chunks,f,protocol=4)
  after=pol.full_state();assert all(np.array_equal(before[n]['variables'][k],after[n]['variables'][k]) for n in before for k in before[n]['variables']);pol.close();return
 rows=list(csv.DictReader((B/'seed_schedule.csv').open()));row=[r for r in rows if r['split']==a.split and (a.split!='train' or (r['replica']==str(a.replica) and r['round']=='1'))][a.seed_index];seeds={k:int(row[k]) for k in ['sumo','lane','tl_action','cav_action']}
 pol=None
 if a.group in ['D','B','C30','C40']:
  from policy import Policies
  pol=Policies(int(row['init_seed'] or (128010000+a.replica)),seeds['tl_action'],seeds['cav_action'])
  if a.checkpoint:pol.restore(a.checkpoint)
  pol.rng={'TL':np.random.RandomState(seeds['tl_action']),'CAV':np.random.RandomState(seeds['cav_action'])}
 offset=max(0,random.Random(seeds['sumo']).randint(-3,3)) if a.split=='test_P' else 0
 ep=Episode(a.output,seeds,a.ssm,a.group,int(a.group[5:]) if a.group.startswith('FIXED') else (40 if a.group in ['A40','C40'] else 30),phase_offset=offset)
 try:
  for t in range(720):
   tl=pol.act('TL',ep.tl_obs())[0] if pol else int(ep.signal.age>=5)
   actions={v:pol.act('CAV',ep.cav_obs(v))[0] if pol else np.array([1.]) for v in ep.selected.values()}
   ep.step(tl,actions)
  result=ep.close();print(json.dumps(result),flush=True)
 finally:
  if pol:pol.close()
if __name__=='__main__':main()
