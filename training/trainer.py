"""Joint on-policy PPO collection; called only by explicit train command.
Selection losses split fragments with V(next same vehicle), never terminal-zero
or another vehicle's bootstrap. Arrival and the 720 s episode end are terminal.
"""
import pickle,time,traceback
from common import *
from engine import *
from policy import Policies,SampleBatch,compute_advantages

def finish(rows,last_value):
 b=SampleBatch({k:np.asarray([r[k] for r in rows]) for k in rows[0]})
 return compute_advantages(b,float(last_value),gamma=.999,lambda_=.97,use_gae=True)

def collect(out,seeds,pol):
 ep=Episode(out,seeds,False,'D');streams={};chunks={'TL':[],'CAV':[]};endings=[]
 def flush(key,last,reason):
  if key not in streams:return
  chunks['TL' if key=='TL' else 'CAV'].append(finish(streams.pop(key),last));endings.append(dict(t=ep.t,vehicle=key,reason=reason,bootstrap=float(last)))
 for t in range(720):
  obs={'TL':ep.tl_obs()};obs.update({v:ep.cav_obs(v) for v in ep.selected.values()});acts={};infos={}
  for k,x in obs.items():acts[k],infos[k]=pol.act('TL' if k=='TL' else 'CAV',x)
  rewards,old=ep.step(acts['TL'],{k:v for k,v in acts.items() if k!='TL'})
  selected=set(ep.selected.values())
  for k,x in obs.items():
   terminal=ep.t==720 or (k!='TL' and k not in ep.ids)
   nxt=ep.tl_obs() if k=='TL' else (ep.cav_obs(k) if k in ep.ids else np.zeros(9,dtype=np.float32))
   info=infos[k];previous=streams.get(k,[]);row=dict(prev_actions=previous[-1]['actions'] if previous else (0 if k=='TL' else np.zeros(1,dtype=np.float32)),prev_rewards=previous[-1]['rewards'] if previous else 0.,obs=x,new_obs=nxt,actions=acts[k],rewards=rewards[k],dones=terminal,vf_preds=info['vf_preds'],behaviour_logits=info['behaviour_logits'],action_logp=info['action_logp'])
   streams.setdefault(k,[]).append(row)
   if terminal:flush(k,0,'horizon' if ep.t==720 else 'arrival')
   elif k!='TL' and k not in selected:
    _,nextinfo=pol.act('CAV',nxt,deterministic=True);flush(k,nextinfo['vf_preds'],'selection_loss_bootstrap')
 assert not streams
 result=ep.close();csvwrite(Path(out)/'fragment_ends.csv',endings)
 return chunks,result

def train(a):
 assert 1<=a.replica<=3 and 1<=a.start_round<=a.rounds<=80
 root=Path(a.output);root.mkdir(parents=True,exist_ok=False)
 write(root/'STATUS.json',dict(stage='initializing',replica=a.replica,round=a.start_round-1,pid=os.getpid()))
 rows=[r for r in csv.DictReader((B/'seed_schedule.csv').open()) if r['split']=='train' and int(r['replica'])==a.replica]
 first=rows[0];pol=Policies(int(first['init_seed']),int(first['tl_action']),int(first['cav_action']))
 if a.checkpoint:
  pol.restore(a.checkpoint);write(root/'RESUME_PROVENANCE.json',dict(parent_checkpoint=str(Path(a.checkpoint).resolve()),parent_sha=sha(a.checkpoint),start_round=a.start_round,config_sha=sha(B/'training_config.json'),optimizer='all TF global variables including Adam slots and beta powers',failed_memory_weights_used=False))
 elif a.start_round!=1:raise RuntimeError('start_round>1 requires checkpoint plus optimizer state')
 pol.save(root/('R%d.pkl'%(a.start_round-1)));rng=np.random.RandomState(int(first['init_seed']));started=time.monotonic()
 for rnd in range(a.start_round,a.rounds+1):
  round_started=time.monotonic();write(root/'STATUS.json',dict(stage='collecting',replica=a.replica,round=rnd,pid=os.getpid(),parallel_episodes=18,last_checkpoint=str(root/('R%d.pkl'%(rnd-1)))))
  rng=np.random.RandomState(int(first['init_seed'])+rnd)
  batches={'TL':[],'CAV':[]};metrics=[]
  import subprocess
  current=root/('R%d.pkl'%(rnd-1));jobs=[]
  for r in [r for r in rows if int(r['round'])==rnd]:
   dest=root/('R%02d_E%02d'%(rnd,int(r['episode'])))
   cmd=[str(PROJECT/'scripts/run_training_episode.sh'),'--evaluation-entry',str(B/'entry.py'),'--output',str(dest),'--mode','collect','--checkpoint',str(current),'--replica',str(a.replica),'--round-number',str(rnd),'--episode-number',r['episode']]
   log=(root/('R%02d_E%02d.console.log'%(rnd,int(r['episode'])))).open('w');jobs.append((subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT),dest,log))
  failures=[]
  for process,dest,log in jobs:
   code=process.wait();log.close()
   if code:failures.append(str(dest));continue
   result=json.loads((dest/'episode.json').read_text());metrics.append(result)
   with (dest/'batch.pkl').open('rb') as f:chunks=pickle.load(f)
   for name in batches:batches[name].extend(chunks[name])
   if result['collisions'] or result['teleports']:failures.append(str(dest))
  if failures:raise RuntimeError('Rollout/safety stop; no failed memory checkpoint saved: '+repr(failures))
  assert len(metrics)==18
  collect_wall=time.monotonic()-round_started;write(root/'STATUS.json',dict(stage='updating',replica=a.replica,round=rnd,pid=os.getpid(),last_checkpoint=str(current)));stats={};epoch_rows=[]
  for name,parts in batches.items():
   batch=SampleBatch.concat_samples(parts);assert name!='TL' or batch.count==12960;adv=batch['advantages'];batch['advantages']=(adv-adv.mean())/max(1e-4,adv.std());updates=[];kls=[]
   update_log=(root/('R%02d_%s_updates.jsonl'%(rnd,name))).open('w')
   for epoch in range(10):
    epoch_start=len(updates);epoch_started=time.monotonic()
    indices=rng.permutation(batch.count)
    for start in range(0,batch.count,128):
     idx=indices[start:start+128];mini=SampleBatch({k:v[idx] for k,v in batch.items()});item=pol.call(name,'learn_on_batch',mini);assert all(np.isfinite(v).all() for v in item['learner_stats'].values() if isinstance(v,(float,int,np.ndarray,np.number))),'Nonfinite learner stats';updates.append(item);update_log.write(json.dumps(dict(epoch=epoch+1,minibatch=start//128+1,stats=item),default=lambda v:v.tolist() if hasattr(v,'tolist') else str(v))+'\n');kls.append((float(item['learner_stats']['kl']),len(idx)))
    epoch_stats=[u['learner_stats'] for u in updates[epoch_start:]];epoch_rows.append(dict(policy=name,epoch=epoch+1,steps=len(epoch_stats),mean_kl=float(np.mean([u['kl'] for u in epoch_stats])),entropy=float(np.mean([u['entropy'] for u in epoch_stats])) if 'entropy' in epoch_stats[0] else None,wall_seconds=time.monotonic()-epoch_started));update_log.flush()
   update_log.close()
   mean_kl=sum(x*n for x,n in kls)/sum(n for _,n in kls);newkl=pol.call(name,'update_kl',mean_kl);stats[name]=dict(samples=batch.count,gradient_steps=len(updates),mean_kl=mean_kl,kl_coefficient=newkl,last=updates[-1])
  assert all(np.isfinite(v).all() for n in pol.full_state().values() for v in n['variables'].values()),'Nonfinite weights/optimizer stop'
  pol.save(root/('R%d.pkl'%rnd));write(root/('R%d.json'%rnd),dict(round=rnd,metrics=metrics,stats=stats,total_wall_seconds=time.monotonic()-started,collect_wall_seconds=collect_wall,round_wall_seconds=time.monotonic()-round_started));csvwrite(root/('R%02d_epochs.csv'%rnd),epoch_rows);print('ROUND_COMPLETE',a.replica,rnd,json.dumps({k:v['samples'] for k,v in stats.items()}),flush=True)
  if rnd%2==0:
   from evaluate import evaluate
   write(root/'STATUS.json',dict(stage='evaluating',replica=a.replica,round=rnd,pid=os.getpid(),last_checkpoint=str(root/('R%d.pkl'%rnd))))
   evaluate(root/('dev_R%d'%rnd),root/('R%d.pkl'%rnd),'dev',a.replica)
 write(root/'STATUS.json',dict(stage='complete',replica=a.replica,round=a.rounds,last_checkpoint=str(root/('R%d.pkl'%a.rounds)),total_wall_seconds=time.monotonic()-started))
 pol.close()
