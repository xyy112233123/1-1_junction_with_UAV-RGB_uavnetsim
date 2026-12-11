#!/usr/bin/env python3
"""Launch a fresh simulation and its independent live view with one command."""
import argparse
import json
import math
from datetime import datetime
from http.server import ThreadingHTTPServer
from pathlib import Path
import signal
import subprocess
import threading

from live_direct import CaseReader, Handler
from audit_direct import write_report

ROOT = Path(__file__).resolve().parents[2]
SUITE = [(3,20,None,0), (3,60,(20,28),15), (6,30,None,0), (6,90,(30,40),20)]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cars',type=int,choices=(1,3,6),default=3)
    parser.add_argument('--seconds',type=float,default=20)
    parser.add_argument('--outage',type=float,nargs=2,metavar=('START','END'))
    parser.add_argument('--recycle-every',type=float,default=0)
    parser.add_argument('--suite',action='store_true',help='Run 3 cars 20/60 s then 6 cars 30/90 s; long cases include outage and replacement')
    parser.add_argument('--include-shadow',action='store_true',help='With --suite, add a 6-car offset-position mesh-shadow test; requires CCSP GUI, temporarily places then restores the drone')
    parser.add_argument('--output',type=Path)
    parser.add_argument('--scene',type=Path,default=ROOT/'artifacts/ccsp-scene/scene.xml')
    parser.add_argument('--port',type=int,default=18766,help='Preferred port; fall back to an available port automatically')
    parser.add_argument('--python',type=Path,default=Path('/home/xyy/miniconda3/envs/carlaAir/bin/python'))
    parser.add_argument('--seed',type=int,default=353)
    parser.add_argument('--samples',type=int,default=1000)
    parser.add_argument('--exit-when-done',action='store_true')
    args=parser.parse_args()
    if not math.isfinite(args.seconds) or not 5<=args.seconds<=120 or abs(args.seconds/.05-round(args.seconds/.05))>1e-6:parser.error('seconds must be 5..120 in multiples of 0.05')
    if not 100<=args.samples<=10000000:parser.error('samples must be 100..10000000')
    if not math.isfinite(args.recycle_every) or args.recycle_every<0:parser.error('recycle-every must be nonnegative')
    if args.outage and (not all(math.isfinite(x) for x in args.outage) or not 0<args.outage[0]<args.outage[1]<args.seconds):parser.error('outage must satisfy 0 < START < END < seconds')
    if not 0<=args.port<=65535:parser.error('port must be 0..65535')
    if not args.python.is_file() or not args.scene.is_file():parser.error('Python interpreter or scene is missing')
    if args.include_shadow and not args.suite:parser.error('--include-shadow requires --suite')
    if args.suite and (args.outage or args.recycle_every):parser.error('--suite defines its own outage/recycle schedule')
    output=(args.output or ROOT/'artifacts'/('live-'+datetime.now().strftime('%Y%m%d-%H%M%S-%f'))).resolve()
    if output.exists():parser.error('Output already exists; use a new directory to avoid showing old data')
    try:server=ThreadingHTTPServer(('127.0.0.1',args.port),Handler)
    except OSError:
        server=ThreadingHTTPServer(('127.0.0.1',0),Handler)
        print(f'端口 {args.port} 已占用，本次改用 {server.server_port}；请打开下面的新地址，旧页面不会自动切换。',flush=True)
    schedule=list(SUITE) if args.suite else [(args.cars,args.seconds,args.outage,args.recycle_every)]
    if args.include_shadow:schedule.append((6,20,None,0))
    output.mkdir(parents=True)
    (output/'RUN_PLAN.json').write_text(json.dumps({'suite':args.suite,'include_shadow':args.include_shadow,'seed':args.seed,'samples':args.samples,
        'schedule':[{'cars':c,'seconds':s,'outage':o,'recycle_every':r} for c,s,o,r in schedule]},indent=2)+'\n')
    server.reader=CaseReader(output/'waiting')
    threading.Thread(target=server.serve_forever,daemon=True).start()
    print(f'实时页面：http://127.0.0.1:{server.server_port}/',flush=True)
    print(f'本次记录：{output}\n仿真使用当前 CARLA 无人机位置；计算可能慢于现实时间。',flush=True)
    print('运行顺序：'+' → '.join(f'{c} 车/{s:g} 秒' for c,s,_,_ in schedule),flush=True)
    print('请保持 CARLA 窗口和启动终端运行；关闭 CARLA 会中断整套测试。',flush=True)
    child=None;case=None;batch=None;code=None
    try:
        for index,(cars,seconds,outage,recycle) in enumerate(schedule,1):
            shadow=args.include_shadow and index==len(schedule)
            batch=output/(f'{index:02d}-{cars}cars-{seconds:g}s'+('-shadow' if shadow else ''))
            case=batch/f'{cars}cars-seed{args.seed}-uavnetsim'
            server.reader=CaseReader(case)
            command=[str(args.python),str(ROOT/'integrations/ccsp/run_benchmark.py'),
                     '--scene',str(args.scene.resolve()),'--output',str(batch),'--cars',str(cars),
                     '--seeds',str(args.seed),'--backends','uavnetsim','--seconds',str(seconds),
                     '--samples',str(args.samples),'--diagnostics','--timeout','3600']
            if shadow:
                command=[str(args.python),str(ROOT/'integrations/ccsp/run_shadow_case.py'),'--scene',str(args.scene.resolve()),
                         '--output',str(batch),'--cars',str(cars),'--seconds',str(seconds),'--seed',str(args.seed),'--samples',str(args.samples)]
                print('遮挡补测：临时将无人机天线置于无线坐标 (300,375,90) m；结束后恢复原位。',flush=True)
            if outage:command+=['--outage',*[str(v) for v in outage]]
            if recycle:command+=['--recycle-every',str(recycle)]
            print(f'[{index}/{len(schedule)}] {cars} 车 / {seconds:g} 仿真秒；页面自动跟随 {case}',flush=True)
            log_path=output/(batch.name+'.log')
            with log_path.open('w',buffering=1) as log:
                child=subprocess.Popen(command,cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1)
                for line in child.stdout:
                    log.write(line);print(line,end='',flush=True)
                code=child.wait();child.stdout.close();child=None
            if code:raise RuntimeError(f'仿真退出码 {code}；完整输出：{log_path}。检查 CARLA 窗口是否仍打开、2000 RPC 是否响应。')
            report=write_report(output)
            if not report['passed']:raise RuntimeError(f'审计未通过：{output}/DIRECT_AUDIT.json')
        if args.suite:
            subprocess.run([str(ROOT.parent/'.venv/bin/python'),str(ROOT/'integrations/ccsp/analyze_geometry.py'),
                            str(output),'--scene',str(args.scene.resolve())],check=True)
            if args.include_shadow:
                from check_stability import check
                acceptance=check(output)
                if not acceptance['passed']:raise RuntimeError(f'整套覆盖验收失败：{output}/ACCEPTANCE.json')
        print(f'完成，逐车统计：{output}/STABILITY_REPORT.md',flush=True)
        if not args.exit_when_done:
            print('页面保留最终记录；Ctrl+C 关闭监控。重新仿真请再次运行本命令。',flush=True)
            threading.Event().wait()
    except KeyboardInterrupt:
        if child and child.poll() is None:
            child.send_signal(signal.SIGINT)
            # Allow the benchmark finally block to restore the world and remove its cars.
            child.wait()
    except Exception as exc:
        failure={'status':'failed','error':str(exc),'exit_code':code,'case':str(case) if case else None,
                 'recorded_at':datetime.now().isoformat(),'scope':'Launcher failure; partial simulation logs retained, not a completed result.'}
        (output/'launcher_failure.json').write_text(json.dumps(failure,ensure_ascii=False,indent=2)+'\n')
        if case is not None:
            case.mkdir(parents=True,exist_ok=True)
            (case/'run_failure.json').write_text(json.dumps(failure,ensure_ascii=False,indent=2)+'\n')
        print(f'运行已停止：{exc}\n失败记录：{output}/launcher_failure.json',flush=True)
        if not args.exit_when_done:
            print('页面保留失败现场；Ctrl+C 关闭。恢复 CARLA 后重新启动仿真。',flush=True)
            try:threading.Event().wait()
            except KeyboardInterrupt:pass
        raise SystemExit(1)
    finally:
        server.shutdown();server.server_close()


if __name__=='__main__':main()
