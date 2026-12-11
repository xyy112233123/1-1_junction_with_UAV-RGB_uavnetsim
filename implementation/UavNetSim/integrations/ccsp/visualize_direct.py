#!/usr/bin/env python3
"""Build a self-contained HTML replay of direct CCSP vehicle/drone traffic."""
import argparse
import json
from pathlib import Path


def lines(path):
    with path.open() as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


def prepare(case):
    frames = list(lines(case/'frames.jsonl'))
    if not frames or any('radio_positions' not in frame for frame in frames):
        raise ValueError('This replay requires frames.jsonl with radio_positions')
    origin = frames[0]['world_s']-frames[0]['elapsed_s']
    timeline = [{'time_s':frame['elapsed_s'], 'positions':frame['radio_positions']}
                for frame in frames]
    states = {}
    acks = {}
    for event in lines(case/'communication.jsonl'):
        kind = event['event']
        if kind == 'sent':
            msg = event['message']
            if msg['type'] == 'vehicle.state' and msg['destination'] == 'drone_1':
                states[msg['message_id']] = {
                    'id':msg['message_id'], 'vehicle':msg['source'],
                    'send_s':msg['send_sim_time_s']-origin, 'payload':msg['payload'],
                    'ttl_s':msg['ttl_s'], 'network':None, 'network_time_s':None,
                    'drone_receive_s':None, 'ack_send_s':None, 'ack_receive_s':None,
                    'ack_network':None, 'ack_network_time_s':None}
            elif msg['type'] == 'vehicle.state.ack' and msg['source'] == 'drone_1':
                acks[msg['message_id']] = msg['payload'].get('ack_for')
                state = states.get(msg['payload'].get('ack_for'))
                if state:
                    state['ack_send_s'] = msg['send_sim_time_s']-origin
        elif kind == 'app_vehicle_state_received':
            state = states.get(event['message_id'])
            if state:
                state['drone_receive_s'] = event['sim_time_s']-origin
        elif kind == 'app_vehicle_state_ack_received':
            state = states.get(event['ack_for'])
            if state:
                state['ack_receive_s'] = event['sim_time_s']-origin
        elif kind == 'network_result':
            identity = event['message_id']
            message_id, _, target = identity.partition('->')
            state = states.get(message_id) if target == 'drone_1' else states.get(acks.get(message_id))
            if state:
                prefix = '' if target == 'drone_1' else 'ack_'
                state[prefix+'network'] = event['status']
                state[prefix+'network_time_s'] = event['ccsp_sim_time_s']-origin
        elif kind in ('dropped','expired'):
            message_id = event.get('message_id')
            target = event.get('destination')
            state = states.get(message_id) if target == 'drone_1' else states.get(acks.get(message_id))
            if state:
                state['network' if target == 'drone_1' else 'ack_network'] = kind
    for state in states.values():
        if state['ack_receive_s'] is not None:
            state['status'] = 'ACK 已收到'
        elif state['drone_receive_s'] is not None:
            state['status'] = '无人机已收到，ACK 未到车'
        elif state['network'] in ('dropped','expired','node_departed'):
            state['status'] = '状态报文未送达'
        elif state['network'] == 'delivered':
            state['status'] = '无线已送达，业务未确认'
        else:
            state['status'] = '未确认'
        state['one_way_ms'] = (round((state['drone_receive_s']-state['send_s'])*1000,1)
                               if state['drone_receive_s'] is not None else None)
        state['round_trip_ms'] = (round((state['ack_receive_s']-state['send_s'])*1000,1)
                                  if state['ack_receive_s'] is not None else None)
    items = sorted(states.values(),key=lambda state:(state['send_s'],state['id']))
    return {'frames':timeline,'states':items,'case':case.name}


HTML = '''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>CCSP 车辆↔无人机通信重放</title>
<style>
:root{font-family:system-ui,sans-serif;color:#e5eef9;background:#0b1625}body{margin:0 auto;max-width:1440px;padding:24px}
h1{margin:0 0 6px;font-size:28px}p{color:#a9bdd4} .metrics{display:flex;gap:12px;flex-wrap:wrap;margin:22px 0}
.metric{background:#17283c;border:1px solid #30445c;border-radius:10px;padding:14px;min-width:145px}.metric b{display:block;font-size:25px;color:#fff}
.panel{background:#101f30;border:1px solid #30445c;border-radius:12px;padding:16px;margin:16px 0}
.controls{display:flex;gap:12px;align-items:center;flex-wrap:wrap}.controls input[type=range]{flex:1;min-width:220px}
button,select{background:#243e5c;color:#fff;border:1px solid #426486;border-radius:6px;padding:8px 12px}
canvas{width:100%;height:480px;background:#0b1725;border-radius:8px;display:block;margin-top:14px}
.legend{display:flex;gap:18px;flex-wrap:wrap;margin-top:12px;color:#bbcee1}.dot{display:inline-block;width:11px;height:11px;border-radius:50%;margin-right:6px}
.tablewrap{overflow:auto;max-height:500px}table{border-collapse:collapse;width:100%;font-size:13px;white-space:nowrap}td,th{padding:8px;border-bottom:1px solid #31445b;text-align:left}tr{cursor:pointer}tr:hover,tr.selected{background:#23435d}
.detail{white-space:pre-wrap;overflow-wrap:anywhere;color:#c8dbef;font-size:13px}
</style></head><body><h1>车辆 → 无人机 → ACK</h1><p id="subtitle"></p>
<div class="metrics" id="metrics"></div><div class="panel"><div class="controls"><button id="play">播放</button><input id="slider" type="range" min="0" value="0"><strong id="clock"></strong><label>车辆 <select id="vehicle"><option value="">全部</option></select></label></div>
<canvas id="map"></canvas><div class="legend"><span><i class="dot" style="background:#39bdf8"></i>车辆</span><span><i class="dot" style="background:#fbbf24"></i>无人机</span><span><i class="dot" style="background:#4ade80"></i>ACK 已收到</span><span><i class="dot" style="background:#fb7185"></i>未确认</span></div></div>
<div class="panel"><h2>状态报文</h2><p>点击一行定位发送时刻；无线送达、无人机业务接收和车辆 ACK 分别显示。</p><div class="tablewrap"><table><thead><tr><th>仿真时间</th><th>车辆</th><th>状态</th><th>车→机业务延迟</th><th>往返延迟</th><th>无线状态 / ACK</th><th>消息 ID</th></tr></thead><tbody id="rows"></tbody></table></div></div>
<div class="panel"><h2>报文详情</h2><div id="detail" class="detail">选择表格中的报文</div></div>
<script id="data" type="application/json">__DATA__</script><script>
const data=JSON.parse(document.getElementById('data').textContent),frames=data.frames,states=data.states;
const slider=document.getElementById('slider'),canvas=document.getElementById('map'),ctx=canvas.getContext('2d');
const vehicle=document.getElementById('vehicle'),rows=document.getElementById('rows');let current=0,timer=null,selected=null;
slider.max=frames.length-1;document.getElementById('subtitle').textContent=data.case+' · '+frames.length+' 帧 · 点击报文可查看车辆状态和收发时间';
const unique=[...new Set(states.map(s=>s.vehicle))].sort();for(const name of unique){const opt=document.createElement('option');opt.value=name;opt.textContent=name;vehicle.append(opt)}
const count=(fn)=>states.filter(fn).length;const cards=[['状态发送',states.length],['无人机业务收到',count(s=>s.drone_receive_s!==null)],['车辆收到 ACK',count(s=>s.ack_receive_s!==null)],['状态无线失败',count(s=>['dropped','expired','node_departed'].includes(s.network))],['ACK 未到车',count(s=>s.drone_receive_s!==null&&s.ack_receive_s===null)]];
for(const [label,value] of cards){const div=document.createElement('div');div.className='metric';const b=document.createElement('b');b.textContent=value;div.append(b,document.createTextNode(label));document.getElementById('metrics').append(div)}
const time=t=>t===null?'—':t.toFixed(2)+' s',ms=t=>t===null?'—':t.toFixed(1)+' ms';
function table(){rows.replaceChildren();for(const s of states){if(vehicle.value&&s.vehicle!==vehicle.value)continue;const tr=document.createElement('tr');if(selected===s.id)tr.className='selected';
for(const value of [time(s.send_s),s.vehicle,s.status,ms(s.one_way_ms),ms(s.round_trip_ms),(s.network||'—')+' / '+(s.ack_network||'—'),s.id]){const td=document.createElement('td');td.textContent=value;tr.append(td)}
tr.onclick=()=>{selected=s.id;document.getElementById('detail').textContent=JSON.stringify(s,null,2);let i=frames.findIndex(f=>f.time_s>=s.send_s);current=i<0?frames.length-1:i;slider.value=current;table();draw()};rows.append(tr)}}
function draw(){const frame=frames[current],rect=canvas.getBoundingClientRect();canvas.width=Math.max(300,Math.floor(rect.width*devicePixelRatio));canvas.height=Math.floor(480*devicePixelRatio);
const w=canvas.width,h=canvas.height,positions=frame.positions,names=Object.keys(positions);const xs=names.map(n=>positions[n][0]),ys=names.map(n=>positions[n][1]);
let minX=Math.min(...xs),maxX=Math.max(...xs),minY=Math.min(...ys),maxY=Math.max(...ys);const span=Math.max(maxX-minX,maxY-minY,80);const cx=(minX+maxX)/2,cy=(minY+maxY)/2;
const pt=n=>{const p=positions[n];return p?[(p[0]-cx)/span*w*.8+w/2,(cy-p[1])/span*h*.8+h/2]:null};ctx.fillStyle='#0b1725';ctx.fillRect(0,0,w,h);
ctx.strokeStyle='#1d3348';ctx.lineWidth=1;for(let x=0;x<w;x+=w/10){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,h);ctx.stroke()}for(let y=0;y<h;y+=h/10){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke()}
for(const s of states){if(s.send_s>frame.time_s||s.send_s<frame.time_s-.6||vehicle.value&&s.vehicle!==vehicle.value)continue;const a=pt(s.vehicle),b=pt('drone_1');if(!a||!b)continue;ctx.strokeStyle=s.ack_receive_s!==null&&s.ack_receive_s<=frame.time_s?'#4ade80':s.drone_receive_s!==null&&s.drone_receive_s<=frame.time_s?'#fbbf24':'#fb7185';ctx.lineWidth=s.id===selected?5:2;ctx.beginPath();ctx.moveTo(...a);ctx.lineTo(...b);ctx.stroke()}
for(const name of names){if(name.startsWith('vehicle_')&&vehicle.value&&name!==vehicle.value)continue;const p=pt(name);ctx.beginPath();ctx.arc(...p,name==='drone_1'?10:7,0,Math.PI*2);ctx.fillStyle=name==='drone_1'?'#fbbf24':name.startsWith('vehicle_')?'#39bdf8':'#94a3b8';ctx.fill();ctx.fillStyle='#e5eef9';ctx.font=`${13*devicePixelRatio}px system-ui`;ctx.fillText(name,p[0]+13,p[1]-10)}
document.getElementById('clock').textContent=frame.time_s.toFixed(2)+' s'}
slider.oninput=()=>{current=Number(slider.value);draw()};vehicle.onchange=()=>{table();draw()};document.getElementById('play').onclick=()=>{if(timer){clearInterval(timer);timer=null;return}timer=setInterval(()=>{current=(current+1)%frames.length;slider.value=current;draw()},70)};window.onresize=draw;table();draw();
</script></body></html>'''


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case',type=Path,help='Benchmark case with frames.jsonl and communication.jsonl')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    data=prepare(args.case)
    blob=json.dumps(data,ensure_ascii=False,allow_nan=False).replace('<','\\u003c')
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(HTML.replace('__DATA__',blob))
    print(json.dumps({'output':str(args.output),'frames':len(data['frames']),
                      'direct_states':len(data['states'])},ensure_ascii=False))


if __name__=='__main__':main()
