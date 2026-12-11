"""Online inference, bounded latest-frame preview, and wall-clock telemetry."""
import csv
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import shutil
import subprocess
from pathlib import Path
import threading
import time

import cv2
import numpy as np
from hover_recording import OrderedWriter
from hover_speed import RoadProjector, speed_estimator_from_args, speed_config, YoloTracker

PAGE = r'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>无人机实时测速</title>
<style>
body{background:#101820;color:#eee;font:17px system-ui;margin:16px}h1{font-size:24px;margin:8px 0}
#stats{white-space:pre-wrap;margin:10px 0}button,select{font:inherit;padding:7px 12px;margin:4px}
#layout{display:flex;gap:16px}#viewport{flex:1;min-width:0;height:74vh;overflow:auto;background:#080d12}
#viewport:fullscreen{height:100vh;width:100vw}#view{display:block;max-width:none;max-height:none}
#speeds{width:240px;max-height:74vh;overflow:auto;font-size:23px;font-variant-numeric:tabular-nums}
.speed{padding:10px;border-bottom:1px solid #456}.hint{font-size:15px;color:#bdcbd8}
@media(max-width:800px){#layout{flex-direction:column}#speeds{width:100%;max-height:25vh}}
</style>
<h1>无人机 · 在线车辆测速</h1><div id="stats">等待相机；首次起飞需要时间…</div>
<div><label>画面缩放 <select id="zoom"><option value="fit">适应窗口</option><option value="1" selected>100%（原始尺寸）</option><option value="1.5">150%</option><option value="2">200%</option><option value="3">300%</option></select></label><button id="fullscreen">画面全屏 / 退出</button><span class="hint">放大后可横向、纵向滚动查看。</span></div>
<div id="layout"><div id="viewport"><img id="view" alt="等待实时检测画面"></div><aside id="speeds">等待车辆轨迹…</aside></div>
<p class="hint">速度单位 km/h；ID 为视觉跟踪 ID。暖机时暂不输出速度。manual 模式请在地图窗口操作 WASD、Space/左 Shift；超出范围暂停测速，返回后重新暖机。延迟为相机回调至服务端发布，不含浏览器绘制。</p>
<script>
const view=document.querySelector('#view'), viewport=document.querySelector('#viewport'), zoom=document.querySelector('#zoom');
function resize(){if(!view.naturalWidth)return;const scale=zoom.value==='fit'?Math.min(viewport.clientWidth/view.naturalWidth,viewport.clientHeight/view.naturalHeight):Number(zoom.value);view.style.width=`${view.naturalWidth*scale}px`;view.style.height=`${view.naturalHeight*scale}px`;}
zoom.onchange=resize;view.onload=resize;window.addEventListener('resize',resize);document.addEventListener('fullscreenchange',resize);
document.querySelector('#fullscreen').onclick=async()=>{try{if(document.fullscreenElement)await document.exitFullscreen();else await viewport.requestFullscreen();}catch(e){document.querySelector('#stats').textContent='浏览器未允许全屏；可使用缩放菜单。';}};
let old=null;async function poll(){try{const r=await fetch('/state',{cache:'no-store'});const s=await r.json();
 document.querySelector('#stats').textContent=s.frame===undefined?'等待起飞和相机…':`飞行 ${s.flight_profile??'hover'} · ${s.measurement_status && s.measurement_status!=='valid'?'测速不可用：'+s.measurement_status:'测速中'} · ${s.manual_command?.input_status==='input_unavailable'?'键盘输入中断，已发送停止指令 · ':''}测速 ${s.speed_estimator??'regression'} · 仿真 ${s.elapsed_s.toFixed(2)} s · 视觉轨迹 ${s.tracks} · 仿真在场 ${s.traffic_actual??"—"}/${s.traffic_target??"—"} · 实际输出 ${s.actual_output_fps.toFixed(2)} FPS\n推理与跟踪 ${s.inference_tracking_ms.toFixed(1)} ms · 回调至发布 ${s.callback_to_publish_ms.toFixed(1)} ms · 含渲染等待 ${s.tick_to_publish_ms.toFixed(1)} ms\n仿真/真实时间 ${s.simulation_realtime_factor.toFixed(2)}× · 最新帧距今 ${s.latest_frame_age_ms.toFixed(0)} ms`;
 if(s.flight_telemetry){const f=s.flight_telemetry;document.querySelector('#stats').textContent+=`\n无人机水平速度 ${f.horizontal_speed_m_s===null?'暖机':f.horizontal_speed_m_s.toFixed(2)+' m/s'} · 升降 ${f.vertical_speed_m_s===null?'暖机':f.vertical_speed_m_s.toFixed(2)+' m/s'} · 相机距路面 ${f.height_above_road_m.toFixed(1)} m（按仿真帧时间测量）`;}
 if(s.frame!==undefined && s.frame!==old){const r=await fetch('/frame.jpg',{cache:'no-store'});if(r.ok){const u=URL.createObjectURL(await r.blob());const prior=view.src;view.src=u;if(prior.startsWith('blob:'))URL.revokeObjectURL(prior);old=s.frame;}
 const list=document.querySelector('#speeds');list.replaceChildren();for(const row of s.vehicles||[]){const item=document.createElement('div');item.className='speed';item.textContent=`#${row.track_id}  ${row.status==='valid'?row.speed_km_h.toFixed(1)+' km/h':row.status==='warming_up'?'暖机中':row.status}`;list.append(item);}if(!list.childNodes.length)list.textContent='当前无车辆轨迹';}
 }catch(e){document.querySelector('#stats').textContent='连接已关闭；已显示帧保留。结果请查看实验目录。';}setTimeout(poll,80)}poll();</script></html>'''


def draw_vehicle_labels(canvas, rows, top_margin=0):
    """Compact labels anchored to each current box, without displaced callouts."""
    for row in rows:
        color = (60,220,70) if row['status'] == 'valid' else (0,190,255)
        x1,y1,x2,y2 = map(int,row['bbox'])
        cv2.rectangle(canvas,(x1,y1),(x2,y2),color,2)
    for row in rows:
        x1,y1,_,_ = map(int,row['bbox'])
        valid = row['status'] == 'valid'
        color = (60,220,70) if valid else (0,190,255)
        value = f'{row["speed_km_h"]:.1f} km/h' if valid else '-- km/h'
        label = f'#{row["track_id"]} {value}'
        scale, thickness, padding = .5, 1, 2
        (width,height),baseline = cv2.getTextSize(label,cv2.FONT_HERSHEY_SIMPLEX,scale,thickness)
        x = max(padding,min(x1,canvas.shape[1]-width-padding-1))
        # Keep the background just above the box; clamp only at image/header edges.
        y = max(top_margin+height+padding,min(y1-baseline-padding-3,
                                              canvas.shape[0]-baseline-padding-1))
        cv2.rectangle(canvas,(x-padding,y-height-padding),
                      (x+width+padding,y+baseline+padding),(15,20,25),-1)
        cv2.putText(canvas,label,(x,y),cv2.FONT_HERSHEY_SIMPLEX,scale,color,thickness,cv2.LINE_AA)



class Preview:
    def __init__(self, port):
        self.lock = threading.Lock()
        self.jpeg = None
        self.state = {'status': 'starting'}
        owner = self
        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                with owner.lock:
                    if self.path == '/':
                        body, mime = PAGE.encode(), 'text/html; charset=utf-8'
                    elif self.path == '/state':
                        state = dict(owner.state)
                        if 'published_monotonic_s' in state:
                            state['latest_frame_age_ms'] = round((time.perf_counter()-state.pop('published_monotonic_s'))*1000, 1)
                        body, mime = json.dumps(state).encode(), 'application/json'
                    elif self.path == '/frame.jpg' and owner.jpeg:
                        body, mime = owner.jpeg, 'image/jpeg'
                    else:
                        self.send_error(404); return
                self.send_response(200); self.send_header('Content-Type', mime)
                self.send_header('Cache-Control', 'no-store'); self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            def log_message(self, *args):
                pass
        self.server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def publish(self, jpeg, state):
        with self.lock:
            self.jpeg, self.state = jpeg, state

    def close(self):
        self.server.shutdown(); self.server.server_close(); self.thread.join(timeout=2)


class LiveSession:
    def __init__(self, args, manifest):
        import ultralytics
        self.args, self.manifest = args, manifest
        self.directory = args.output / args.analysis_name
        self.directory.mkdir(exist_ok=False)
        self.preview = Preview(args.preview_port)
        self.files = []
        self.observations = []
        self.timings = []
        self.started = None
        self.closed = False
        self.best = -1
        self.population = {}
        self.video = None
        self.recorder = OrderedWriter()
        self.processor = OrderedWriter(capacity=1)
        try:
            print(f'实时画面：http://127.0.0.1:{args.preview_port} （正在加载模型）', flush=True)
            self.tracker = YoloTracker(args.weights, args.imgsz, args.device, args.confidence, stabilize_camera=manifest.get('flight_profile') in {'patrol','manual'})
            # Warm GPU kernels without populating track history.
            self.tracker.model.predict(np.zeros((args.resolution,args.resolution,3),np.uint8),
                imgsz=args.imgsz, device=args.device, verbose=False)
            self.history = speed_estimator_from_args(args)
            from cotv.map_adapter import load_lanes
            from cotv.observation_adapter import ObservationAdapter
            self.control_lanes = load_lanes(args.ccsp/'runtime/junction353.json',
                args.ccsp/'source/baidutest2test.xodr')
            self.control_adapter = ObservationAdapter(self.control_lanes)
            request = {'mode':'live', 'weights':str(args.weights),
                'weights_sha256':hashlib.sha256(args.weights.read_bytes()).hexdigest(),
                'ultralytics':ultralytics.__version__, 'imgsz':args.imgsz, 'window_s':args.window, **speed_config(args),
                'flight_profile':manifest.get('flight_profile','hover'), 'pose_compensation':'per-image camera extrinsics',
                'tracking_coordinate_frame':'fixed reference camera' if manifest.get('flight_profile') in {'patrol','manual'} else 'image',
                'confidence':args.confidence, 'training_provenance':json.loads(args.weights.with_suffix('.json').read_text())
                    if args.weights.with_suffix('.json').exists() else None,
                'source_sha256':{name:hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                    for name in ['hover_live.py','hover_speed.py','run_hover_speed.py','evaluate_hover_speed.py','hover_recording.py','hover_traffic.py','hover_motion.py','hover_manual.py']}}
            (self.directory/'request.json').write_text(json.dumps(request,indent=2))
            self.log = self.open('observations.jsonl')
            self.control_log = self.open('control_fields.jsonl')
            self.speed_file = self.open('VISUAL_SPEED.csv')
            self.speed = csv.DictWriter(self.speed_file, fieldnames=['frame','sim_time_s','track_id','status','speed_m_s','speed_km_h'])
            self.speed.writeheader()
            self.timing_file = self.open('TIMING.csv')
            self.timing = csv.DictWriter(self.timing_file,fieldnames=['frame','elapsed_s','inference_tracking_ms','callback_to_publish_ms','tick_to_publish_ms','output_interval_ms','wall_elapsed_s','actual_output_fps','simulation_realtime_factor'])
            self.timing.writeheader()
            self.video = cv2.VideoWriter(str(self.directory/'annotated.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),10,(args.resolution,args.resolution))
            if not self.video.isOpened():
                raise RuntimeError('Cannot open online recording')
        except BaseException:
            self.close()
            raise

    def open(self, name):
        f = (self.directory/name).open('w',buffering=1)
        self.files.append(f)
        return f

    def start(self):
        self.started = time.perf_counter()
        self.last_published = self.started

    def set_population(self, actual, target):
        # Simulator telemetry only; never passed to detection or association.
        self.population = {'traffic_actual': actual, 'traffic_target': target}
    def submit(self, image, frame, received, tick_started):
        # One outstanding inference: overlap the next sensor tick with processing.
        # Only this worker mutates detector/tracker/filter state; source order is retained.
        self.processor.submit(self.process, image, frame, received, tick_started, dict(self.population))

    def process(self, image, frame, received, tick_started, population):
        t0 = time.perf_counter()
        projector = RoadProjector(self.manifest['width'],self.manifest['height'],self.manifest['fov_deg'],frame['camera_to_world'],self.manifest['road_plane'])
        from hover_manual import track_frame
        detections, tracks = track_frame(self.tracker, self.history, frame, projector, image)
        rows = self.history.update(frame['sim_time_s'],tracks,projector)
        from cotv.observation_adapter import covered_lanes
        control_fields = self.control_adapter.update(frame['sim_time_s'], rows,
            coverage=covered_lanes(self.control_lanes, projector, self.manifest['road_plane']),
            measurement_valid=frame.get('measurement_status','valid') == 'valid')
        self.control_log.write(json.dumps({'frame':frame['frame'], **control_fields},
                                          allow_nan=False)+'\n')
        inferred = time.perf_counter()
        observed = {**{k:frame[k] for k in ['frame','sim_time_s','elapsed_s']},'detections':detections,'tracks':rows, 'measurement_status':frame.get('measurement_status','valid')}
        self.observations.append(observed)
        self.log.write(json.dumps(observed,allow_nan=False)+'\n')
        for row in rows:
            self.speed.writerow({'frame':frame['frame'],'sim_time_s':frame['sim_time_s'],
                **{k:row.get(k) for k in ['track_id','status','speed_m_s','speed_km_h']}})
        canvas = image.copy()
        draw_vehicle_labels(canvas, rows, top_margin=76)
        measurement = frame.get('measurement_status','valid')
        previous=self.timings[-1] if self.timings else None
        cv2.rectangle(canvas,(0,0),(canvas.shape[1],75),(25,25,25),-1)
        cv2.putText(canvas,f'LIVE {self.manifest.get("flight_profile","hover")} | sim {frame["elapsed_s"]:.2f}s | {len(rows)} tracks | {self.args.speed_estimator}',(15,28),cv2.FONT_HERSHEY_SIMPLEX,.7,(255,255,255),2)
        if previous:
            cv2.putText(canvas,f'Wall output {previous["actual_output_fps"]:.1f} FPS | callback->publish {previous["callback_to_publish_ms"]:.1f} ms (previous frame)',(15,60),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),1)
        if measurement != 'valid':
            cv2.putText(canvas, 'SPEED UNAVAILABLE: '+measurement, (15,100), cv2.FONT_HERSHEY_SIMPLEX,.65,(0,0,255),2)
        ok,jpg=cv2.imencode('.jpg',canvas,[cv2.IMWRITE_JPEG_QUALITY,85])
        if not ok:
            raise RuntimeError('Preview JPEG encoding failed')
        now=time.perf_counter(); elapsed=now-self.started
        timing={'frame':frame['frame'],'elapsed_s':frame['elapsed_s'],
            'inference_tracking_ms':(inferred-t0)*1000,'callback_to_publish_ms':(now-received)*1000,
            'tick_to_publish_ms':(now-tick_started)*1000,'output_interval_ms':(now-self.last_published)*1000,
            'wall_elapsed_s':elapsed,'actual_output_fps':(len(self.timings)+1)/elapsed,
            'simulation_realtime_factor':frame['elapsed_s']/elapsed}
        self.preview.publish(jpg.tobytes(),{'status':'running','measurement_status':measurement,'manual_command':frame.get('manual_command'),'flight_telemetry':frame.get('flight_telemetry'),'speed_estimator':self.args.speed_estimator,'flight_profile':self.manifest.get('flight_profile','hover'),**timing,**population,'tracks':len(rows),'vehicles':[{k:r.get(k) for k in ('track_id','status','speed_km_h')} for r in rows],'published_monotonic_s':now})
        self.last_published=now
        self.timings.append(timing); self.timing.writerow(timing)
        score=sum(r['status']=='valid' for r in rows)
        save_preview=score>self.best
        self.best=max(self.best,score)
        self.recorder.submit(self.record, image.copy(), canvas, frame['image'], save_preview)
        if len(self.timings)%50==0:
            print(f'在线 {len(self.timings)} 帧 | {timing["actual_output_fps"]:.2f} FPS | 延迟 {timing["callback_to_publish_ms"]:.1f} ms',flush=True)

    def record(self, image, canvas, filename, save_preview):
        if not cv2.imwrite(str(self.args.output/filename),image,[cv2.IMWRITE_JPEG_QUALITY,95]):
            raise RuntimeError('Raw image write failed')
        self.video.write(canvas)
        if save_preview and not cv2.imwrite(str(self.directory/'preview.jpg'),canvas):
            raise RuntimeError('Preview image write failed')

    def close(self):
        if self.closed:
            return
        self.closed=True
        try:
            try:
                self.processor.close()
            finally:
                self.recorder.close()
        finally:
            if self.video:
                self.video.release()
            for f in self.files:
                f.close()
            self.preview.close()
        ended=time.perf_counter()
        if self.timings:
            summary={'processed_frames':len(self.timings),'active_wall_s':ended-self.started,
                'actual_output_fps':len(self.timings)/(ended-self.started),
                'simulation_realtime_factor':self.timings[-1]['elapsed_s']/(ended-self.started),
                'scheduling':'unpaced synchronous capture; 20 physics ticks and 10 camera images per simulation second; one outstanding inference overlaps the next capture; bounded ordered recording; all workers drained before summary; no frame drops',
                'latency_scope':'wall monotonic clock; callback_to_publish excludes sensor rendering and browser/network; tick_to_publish includes both physics ticks and camera render wait; neither includes browser paint',
                'speed_window_s':self.args.window, **speed_config(self.args)}
            for key in ['inference_tracking_ms','callback_to_publish_ms','tick_to_publish_ms','output_interval_ms']:
                v=np.array([r[key] for r in self.timings]); summary[key]={'mean':float(v.mean()),'p50':float(np.median(v)),'p95':float(np.percentile(v,95)),'max':float(v.max())}
            (self.directory/'PERFORMANCE.json').write_text(json.dumps(summary,indent=2))

    def finish(self):
        from evaluate_hover_speed import evaluate, write_report
        ffmpeg = shutil.which('ffmpeg')
        if not ffmpeg:
            try:
                import imageio_ffmpeg
                ffmpeg = imageio_ffmpeg.get_ffmpeg_exe()
            except ImportError:
                pass
        if ffmpeg:
            converted = self.directory/'annotated-h264.mp4'
            subprocess.run([ffmpeg,'-loglevel','error','-y','-i',str(self.directory/'annotated.mp4'),
                '-c:v','libx264','-preset','fast','-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(converted)],check=True)
            converted.replace(self.directory/'annotated.mp4')
        report=evaluate(self.args.output,self.directory,self.observations)
        write_report(self.args.output,self.directory,report)
        print(f'在线结果：{self.directory}/REPORT.html；性能：PERFORMANCE.json',flush=True)
