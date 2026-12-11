#!/usr/bin/env python3
"""Matched simulation-time CCSP communication benchmark; no camera observations."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import threading
import time


def summarize(directory):
    rows = [json.loads(p.read_text()) for p in sorted(directory.glob('*/result.json'))]
    (directory/'summary.json').write_text(json.dumps({'scope':'communication benchmark; no image observations or causal control-benefit claim','cases':rows},indent=2))
    lines = ['# CCSP 通信对照结果', '', '相同配置、种子与仿真时长；闭环控制可能改变车辆轨迹。未采集图像，不能据此判断完整感知控制收益。', '',
             '| 后端 | 车辆目标 | 种子 | 仿真秒 | 计算秒 | 实时率 | 应用投递 | 到期 | 控制成功 ACK | 状态 |',
             '| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |']
    for row in rows:
        n=row.get('communication',{});acks=sum(v for k,v in n.get('application_acks',{}).items() if k.endswith(':applied'))
        lines.append(f"| {row['backend']} | {row['cars']} | {row['seed']} | {row['simulated_s']:.2f} | {row['compute_wall_s']:.2f} | {row['real_time_factor']:.3f} | {n.get('delivered',0)} | {n.get('expired',0)} | {acks} | {row['status']} |")
    lines += ['', '实时率 = 仿真秒 / 运行墙钟秒（首帧准备到通信线程结束，包含逐帧通信、记录及线程清理，不含首帧前的工作进程准备；首次射线追踪/JIT 若发生在窗口内则计入）。应用广播按接收者统计；结束时待发送/待投递报文不计为失败。每个 result.json 保留运行/总耗时、清理、配置及完整通信统计。']
    (directory/'SUMMARY.md').write_text('\n'.join(lines)+'\n')
    return rows


def run_case(args, case_dir, backend, cars, seed):
    import carla
    from j353_traffic import TrafficFlow
    if getattr(args,"fixed_demand",False):
        from fixed_demand import fixed_flow_class
        TrafficFlow=fixed_flow_class(TrafficFlow)
    from j353_cooperative import CooperativeSession
    case_dir.mkdir()
    client=carla.Client('127.0.0.1',2000);client.set_timeout(15)
    world=client.get_world();original=world.get_settings()
    if original.synchronous_mode or list(world.get_actors().filter('vehicle.*')):
        raise RuntimeError('Requires idle world: no cars and no synchronous tick owner')
    cfg=json.loads((args.ccsp/'runtime/junction353.json').read_text())
    ids={info['signal_id'] for a in cfg['approaches'] for info in a['movements'].values()}
    lights={a.get_opendrive_id():a for a in world.get_actors().filter('traffic.traffic_light') if a.get_opendrive_id() in ids}
    if set(lights)!=ids:raise RuntimeError('Missing junction signals')
    saved={sid:(a.get_green_time(),a.get_yellow_time(),a.get_red_time(),a.is_frozen()) for sid,a in lights.items()}
    flow=None;session=None;ready=threading.Event();errors=[];ticks=0;compute_start=None;compute_end=None
    next_recycle = getattr(args,"recycle_every",0) or float("inf")
    count=round(args.seconds/.05);wall_start=time.monotonic();vehicle_samples=0;speed_sum=0.;stopped_samples=0
    initial_drone=[{'id':a.id,'xyz':[a.get_location().x,a.get_location().y,a.get_location().z]} for a in world.get_actors().filter('airsim.drone')]
    frames=(case_dir/'frames.jsonl').open('w', buffering=1)
    def before_tick(frame):
        nonlocal compute_start, next_recycle
        if not ready.wait(5):raise RuntimeError('Benchmark initialization handshake timeout')
        if ticks==0:
            compute_start=time.monotonic()
            for light in lights.values():
                light.set_green_time(12);light.set_yellow_time(3);light.set_red_time(2)
            lights[sorted(ids)[0]].reset_group()
            lights[sorted(ids)[0]].freeze(False)
        elapsed = round(ticks*.05,6)
        if elapsed >= next_recycle and flow.vehicles:
            actor_id = min(flow.vehicles)
            car,record = flow.vehicles.pop(actor_id)
            car.set_autopilot(False,8053)
            car.destroy()
            flow.stats['despawned'] += 1
            flow.stats['events'].append({'type':'despawn','actor_id':actor_id,
                                        'sim_time_s':elapsed,'reason':'scheduled_recycle'})
            next_recycle += args.recycle_every
        flow.update(elapsed)
        session.update_vehicles({i:r for i,(_,r) in flow.vehicles.items()})
    def after_tick(frame):
        nonlocal ticks,compute_end,vehicle_samples,speed_sum,stopped_samples
        ticks+=1;data=[]
        for identifier in sorted(flow.vehicles):
            actor=frame.find(identifier)
            if actor is None:continue
            p=actor.get_transform().location;v=actor.get_velocity();speed=math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z)
            data.append({'actor_id':identifier,'xyz':[p.x,p.y,p.z],'speed_m_s':speed})
            vehicle_samples+=1;speed_sum+=speed;stopped_samples+=int(speed<1)
        session.bus.sample(frame,flow.vehicles)
        frames.write(json.dumps({'step':ticks,'elapsed_s':ticks*.05,'world_s':frame.timestamp.elapsed_seconds,'vehicles':data,'radio_positions':session.bus.positions})+'\n')
        if ticks>=count:
            session.stop.set()
    try:
        for light in lights.values():light.freeze(True)
        flow=TrafficFlow(client,world,cfg,target=cars,spawn_every_s=1,seed=seed)
        session=CooperativeSession(cfg,case_dir,port=0,seed=seed,passive=backend=='passive',network_options={
            'backend':'application' if backend in ('application','passive') else 'uavnetsim',
            'scene':str(args.scene.resolve()),'seed':seed,'samples':args.samples,
            'tx_power_w':0 if backend=='outage' else None,
            'before_tick':before_tick,'after_tick':after_tick,
            'outage':getattr(args,'outage',None),'diagnostics':getattr(args,'diagnostics',False)})
        ready.set()
        while session.thread.is_alive() and time.monotonic()-wall_start<args.timeout:
            session.thread.join(.2)
        if session.thread.is_alive():raise TimeoutError('Case exceeded wall-time budget')
        compute_end=time.monotonic()
        if session.error:raise RuntimeError(session.error)
        if ticks!=count:raise RuntimeError(f'Expected {count} frames, got {ticks}')
    except Exception as exc:
        errors.append(repr(exc))
    finally:
        ready.set()
        if session:
            try:session.close()
            except Exception as exc:errors.append('session cleanup: '+repr(exc))
        if session and session.thread.is_alive():
            raise RuntimeError('Worker still owns world: refuse to mutate/reset it')
        if flow:flow.close()
        for sid,(green,yellow,red,frozen) in saved.items():
            try:
                light=lights[sid];light.set_green_time(green);light.set_yellow_time(yellow);light.set_red_time(red);light.freeze(frozen)
            except Exception as exc:errors.append('signal cleanup: '+repr(exc))
        frames.close()
    settings=world.get_settings()
    restored=settings.synchronous_mode==original.synchronous_mode and settings.fixed_delta_seconds==original.fixed_delta_seconds
    remaining=len(list(world.get_actors().filter('vehicle.*')))
    if not restored or remaining:errors.append('World settings or cars not restored')
    net=session.snapshot() if session else {}
    elapsed=(compute_end or time.monotonic())-compute_start if compute_start else 0
    result={'backend':backend,'cars':cars,'seed':seed,'seconds_requested':args.seconds,'samples':args.samples,
        'fixed_delta_s':.05,'simulated_s':ticks*.05,'compute_wall_s':elapsed,
        'total_wall_s':time.monotonic()-wall_start,'real_time_factor':ticks*.05/elapsed if elapsed else 0,
        'status':'failed' if errors else 'passed','errors':errors,
        'scene':str(args.scene.resolve()),'scene_manifest_sha256':hashlib.sha256(args.scene.with_name('ccsp_manifest.json').read_bytes()).hexdigest(),
        'initial_drone':initial_drone,'observation_source':'none; image RPC disabled',
        'traffic_clock':'relative simulation seconds','traffic':flow.stats if flow else {},'communication':net,
        'mean_vehicle_speed_m_s':speed_sum/vehicle_samples if vehicle_samples else None,
        'stopped_vehicle_sample_fraction':stopped_samples/vehicle_samples if vehicle_samples else None,
        'stopped_vehicle_s':stopped_samples*.05,
        'observed_vehicle_s':vehicle_samples*.05,
        'fixed_demand':getattr(args,'fixed_demand',False),
        'scenario':{'outage':getattr(args,'outage',None),'recycle_every':getattr(args,'recycle_every',0)},
        'cleanup':{'world_settings_restored':restored,'remaining_cars':remaining}}
    (case_dir/'result.json').write_text(json.dumps(result,indent=2))
    print(json.dumps({k:result[k] for k in ['backend','cars','seed','status','simulated_s','compute_wall_s']}),flush=True)
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ccsp',type=Path,default=Path('/ssd/xyy/for_carla/custom_maps/ccsp'))
    p.add_argument('--scene',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--cars',type=int,nargs='+',default=[3])
    p.add_argument('--seeds',type=int,nargs='+',default=[353,354,355])
    p.add_argument('--backends',nargs='+',choices=['application','uavnetsim','outage','passive'],default=['application','uavnetsim','outage'])
    p.add_argument('--fixed-demand',action='store_true',help='Finite exact route/time cohort; abort if blocked; no replacement')
    p.add_argument('--outage',type=float,nargs=2,metavar=('START','END'),help='Zero RF power interval in simulation seconds, then recover')
    p.add_argument('--recycle-every',type=float,default=0,help='Retire oldest car at this interval, and let traffic flow replace it')
    p.add_argument('--diagnostics',action='store_true',help='Record per-vehicle latest-state and queue snapshots')
    p.add_argument('--seconds',type=float,default=20)
    p.add_argument('--samples',type=int,default=1000)
    p.add_argument('--timeout',type=float,default=600)
    args=p.parse_args()
    if not math.isfinite(args.seconds) or not 5<=args.seconds<=120 or abs(args.seconds/.05-round(args.seconds/.05))>1e-6:
        p.error('seconds must be 5..120, in multiples of 0.05')
    if any(not 1<=n<=50 for n in args.cars) or any(len(set(v))!=len(v) for v in [args.cars,args.seeds,args.backends]):p.error('cars 1..50; no duplicate cases')
    if not math.isfinite(args.timeout) or args.timeout<=0:p.error('timeout must be positive')
    if not 100<=args.samples<=10000000:p.error('samples 100..10000000')
    if args.outage and (not all(math.isfinite(x) for x in args.outage) or not 0 < args.outage[0] < args.outage[1] < args.seconds):p.error('outage must satisfy 0 < START < END < seconds')
    if not math.isfinite(args.recycle_every) or args.recycle_every < 0:p.error('recycle-every must be nonnegative')
    if args.fixed_demand and args.recycle_every:p.error('fixed-demand conflicts with recycling')
    args.scene=args.scene.resolve(strict=True)
    args.output.mkdir(parents=True,exist_ok=False)
    request={k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()}
    sources=[Path(__file__),Path(__file__).with_name('cooperative_backend.py'),
             Path(__file__).with_name('bridge.py'),Path(__file__).with_name('fixed_demand.py'),Path(__file__).resolve().parents[2]/'simulator/external.py',
             args.ccsp/'scripts/j353_cooperative.py',args.ccsp/'scripts/j353_traffic.py',args.ccsp/'scripts/j353_network.py',
             args.ccsp/'runtime/junction353.json']
    request['source_sha256']={str(p.resolve()):hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    (args.output/'request.json').write_text(json.dumps(request,indent=2))
    sys.path[:0]=[str(args.ccsp/'python_api'),str(args.ccsp/'scripts')]
    for cars in args.cars:
        for seed in args.seeds:
            for backend in args.backends:
                try:
                    result=run_case(args,args.output/f'{cars}cars-seed{seed}-{backend}',backend,cars,seed)
                except Exception as exc:
                    (args.output/'failure.json').write_text(json.dumps({'backend':backend,'cars':cars,'seed':seed,'error':repr(exc)},indent=2))
                    summarize(args.output)
                    raise
                summarize(args.output)
                if result['status']!='passed':raise SystemExit('Case failed; inspect result.json; stopped remaining cases')


if __name__=='__main__':main()
