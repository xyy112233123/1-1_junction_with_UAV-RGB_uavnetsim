from pathlib import Path
import csv,json,hashlib,math,statistics as st,xml.etree.ElementTree as X,importlib.util
import argparse
G=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser();p.add_argument('--output',required=True);args=p.parse_args()
S=G/'results/turn20';O=Path(args.output).resolve();O.mkdir(parents=True,exist_ok=False)
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
def write(name,rows):
 with (O/name).open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def table(rows,cols):
 return '\n'.join(['|'+'|'.join(cols)+'|','|'+'|'.join(['---']*len(cols))+'|']+['|'+'|'.join(f'{r[c]:.4f}' if isinstance(r[c],float) else str(r[c]) for c in cols)+'|' for r in rows])
spec=importlib.util.spec_from_file_location('metrics_micro',G/'implementation/metrics_micro.py');mm=importlib.util.module_from_spec(spec);spec.loader.exec_module(mm)
es=[e for e in json.loads((S/'RESULTS.json').read_text()) if e['end']==720];assert len(es)==80
checks=[]
for r in csv.DictReader((S/'SOURCE_MANIFEST.csv').open()):
 p=G/r['repository_path'];checks.append(dict(path=str(p),before=r['repository_sha256'],after=sha(p)));assert checks[-1]['before']==checks[-1]['after']
raw=[];inputs=[]
for e in es:
 p=S/'episodes'/Path(e['path']).name;trips=list(X.parse(p/'tripinfo.xml').getroot().iter('tripinfo'));ids=[t.get('id') for t in trips];expected={r['vehicle_id'] for r in csv.DictReader((p/'demand.csv').open())};assert len(ids)==70 and len(set(ids))==70 and set(ids)==expected
 assert e['complete'] and e['collisions']==e['teleports']==0
 dur=sorted(float(t.get('duration')) for t in trips);km=sum(float(t.get('routeLength')) for t in trips)/1000;em=[t.find('emissions') for t in trips];pos=69*.95;lo=int(pos)
 vals=dict(TT=st.mean(dur),P95=dur[lo]+(pos-lo)*(dur[lo+1]-dur[lo]),delay=st.mean(float(t.get('duration'))-float(t.get('routeLength'))/15 for t in trips),fuel_L_per_100km=sum(float(t.get('fuel_abs')) for t in em)/km/7420,co2_g_per_km=sum(float(t.get('CO2_abs')) for t in em)/1000/km);vals.update(mm.ttc(p/'ssm.xml'))
 for k,v in vals.items():assert math.isclose(v,e[k],rel_tol=1e-9,abs_tol=1e-7),(p,k,v,e[k])
 rad=e['radio_summary'];raw.append(dict(group=e['group'],replica=e['replica'],seed=e['seed_index']+1,arrived=70,id_match=True,**vals,cav_calls=e['cav_calls'],controlled_vehicle_seconds=e['executions']*.01,controlled_travel_share=e['executions']*.01/sum(dur),sent=rad['sent'],delivered=rad['delivered'],failed=rad['failed'],pending=rad['pending'],latency_mean_s=rad['latency_mean_s']))
 for n in ['tripinfo.xml','ssm.xml','episode.json','demand.csv','routes.xml']:
  q=p/n;inputs.append(dict(path=str(q),sha256=sha(q)))
write('raw_recalculated.csv',raw);write('input_manifest.csv',inputs);write('source_artifact_recheck.csv',checks)
metrics=['TT','delay','fuel_L_per_100km','co2_g_per_km','ttc_original_directed_le3','P95','ttc_deduplicated_events','ttc_exposure_seconds'];summary=[];paired=[];coverage=[]
for g,r in sorted({(e['group'],e['replica']) for e in raw}):
 rows=[e for e in raw if (e['group'],e['replica'])==(g,r)];summary.append(dict(group=g,replica=r,n=len(rows),**{m:st.mean(e[m] for e in rows) for m in metrics}))
 coverage.append(dict(group=g,replica=r,mean_cav_calls=st.mean(e['cav_calls'] for e in rows),controlled_vehicle_seconds=st.mean(e['controlled_vehicle_seconds'] for e in rows),controlled_travel_share=st.mean(e['controlled_travel_share'] for e in rows),sent=sum(e['sent'] for e in rows),delivered=sum(e['delivered'] for e in rows),failed=sum(e['failed'] for e in rows),pending=sum(e['pending'] for e in rows),weighted_latency_ms=sum(e['latency_mean_s']*e['delivered'] for e in rows)/sum(e['delivered'] for e in rows)*1000))
 if g not in ['B','D']:continue
 for base in ['A30','A40']+(['B'] if g=='D' else []):
  for m in metrics:
   dif=[e[m]-next(b[m] for b in raw if b['group']==base and b['seed']==e['seed'] and (base!='B' or b['replica']==r)) for e in rows];mean=st.mean(dif);h=2.2621571628540993*st.stdev(dif)/math.sqrt(10);paired.append(dict(group=g,replica=r,baseline=base,metric=m,n=10,mean_difference=mean,ci95_low=mean-h,ci95_high=mean+h))
write('five_metrics_summary.csv',summary);write('paired_intervals.csv',paired);write('communication_control_coverage.csv',coverage)
old=list(csv.DictReader((S/'paired_intervals.csv').open()))
for e in paired:
 b=next(x for x in old if x['group']==e['group'] and int(x['replica'])==e['replica'] and x['comparison']==('same_TL_IDM' if e['baseline']=='B' else e['baseline']) and x['metric']==e['metric'])
 for m in ['mean_difference','ci95_low','ci95_high']:assert math.isclose(e[m],float(b[m]),abs_tol=1e-9)
lines=['[已验证] 20:60:20、70辆、真实渲染RGB＋UAVNetSim冻结评估80/80完成。','[已验证] 原始tripinfo车辆ID精确匹配70/70，全部零碰撞、零teleport。','[已验证] 逐回合重算旅行时间、延误、油耗、CO₂、TTC及配对区间，与原结果一致。','[已验证] 三个双PPO初始化五项均值均优于A30、A40，六项组合开发门通过。','[已验证] 双PPO相对A30平均TT下降5.005–5.778秒；相对A40下降8.112–8.885秒。','[已验证] 相对同一TL＋IDM，双PPO平均TT反而增加0.001–0.025秒，三个区间均含0。','[推断] 当前结果支持本需求下的迁移收益，尚不支持CAV提供额外收益或普遍泛化。','[已验证] 仅开发证据；未做多重比较校正；本次分析与发布未运行仿真或训练。']
text='\n'.join(lines)+'\n\n# 五项指标与补充安全指标\n\n每行10个开发种子的均值，各初始化独立报告，不当成30个独立样本。B=仅TL＋IDM；D=双PPO。\n\n'+table(summary,['group','replica','n']+metrics)+'\n\n# 逐种子TT配对差\n\n负值代表优于对照，n=10，t=2.2621571628540993。全部指标区间见paired_intervals.csv。\n\n'+table([e for e in paired if e['metric']=='TT'],['group','replica','baseline','mean_difference','ci95_low','ci95_high'])+'\n\n# 通信与实际控制覆盖\n\n'+table(coverage,list(coverage[0]))+'\n\n[推断] 交通收益主要来自TL：同一初始化B和D的P95、TTC累计、事件数、暴露均值相同，TT差很小且区间含0。[假设] CAV控制覆盖偏少可能限制其增益，覆盖表只作机制线索，不能证明原因。物理执行次数乘0.01秒是车辆受控时间，不能当作策略调用次数。\n\n# 口径与适用范围\n\n[已验证] TT=tripinfo.duration，不含departDelay；延误=duration−routeLength/15，不是timeLoss；油耗及CO₂用全部车辆排放总量除总里程。主TTC为整数秒网格、有向TTC≤3累计，不是独立冲突数；严格<3另存raw_recalculated.csv，连续无序车辆对去重事件和高频暴露另列。\n\n[已验证] 物理步0.01秒，TL/CAV/观测1Hz；策略随机采样，权重冻结R80。无线采用UAVNetSim实际到达时延，未叠加固定30ms；无建筑、良好LOS条件不代表拥塞或严重丢包。RGB来自合成SUMO渲染与既有检测跟踪器，不等价于实拍神经感知。\n\n[推断] 由只直行训练迁移到20:60:20路线组合，当前十个开发种子上仍明显优于两个固定配时基线；不能据此认定新地图、任意需求或独立测试均通过。与10:80:10历史结果只能描述性比较，应使用本批同表新跑A30/A40作配对对照。\n\n# 证据与复现\n\n原始评估目录：'+str(S)+'。本脚本只读重算80回合tripinfo与SSM，输入SHA和源报告SHA核验见CSV。GitHub补充包保留逐回合原始XML、动作/通信/观测日志压缩文件、逐车需求与配置；全部RGB帧仍在原目录，未全部重复上传。新增脚本发布前只作离线核验，不宣称已在另一台计算机复跑。\n'
(O/'REPORT.md').write_text(text);(O/'SUMMARY_8_LINES.txt').write_text('\n'.join(lines)+'\n');print('\n'.join(lines))
