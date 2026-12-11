"""Post-hoc evaluation only; CARLA truth never feeds visual estimation."""
import csv
import html
import json
from collections import defaultdict

import numpy as np

from hover_speed import RoadProjector, fit_velocity


def bbox_iou(a, b):
    left, top = max(a[0], b[0]), max(a[1], b[1])
    right, bottom = min(a[2], b[2]), min(a[3], b[3])
    intersection = max(0, right-left) * max(0, bottom-top)
    union = (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - intersection
    return intersection / union if union > 0 else 0.


def associate(tracks, vehicles, min_iou=.1):
    import lap
    if not tracks or not vehicles:
        return []
    # A clipped box at the image boundary can weakly overlap the next car's
    # projected box after its real owner leaves the fully-visible truth set.
    # Require physical center agreement before scoring an ID association.
    costs = np.asarray([[1-bbox_iou(t['bbox'], v['image_bbox'])
                         if ('world_xy_m' not in t or 'xyz' not in v or
                             np.linalg.norm(np.asarray(t['world_xy_m'])-np.asarray(v['xyz'][:2])) <= 2.5)
                         else 2. for v in vehicles] for t in tracks])
    _, assignment, _ = lap.lapjv(costs, extend_cost=True, cost_limit=1-min_iou)
    return [(i, int(j)) for i, j in enumerate(assignment) if j >= 0]


def error_stats(rows, column):
    errors = np.asarray([r[column] for r in rows if r.get(column) is not None], dtype=float)
    if len(errors) == 0:
        return {'samples': 0, 'mae_m_s': None, 'rmse_m_s': None, 'p95_abs_m_s': None, 'bias_m_s': None}
    return {'samples': len(errors), 'mae_m_s': float(np.mean(np.abs(errors))),
            'rmse_m_s': float(np.sqrt(np.mean(errors**2))),
            'p95_abs_m_s': float(np.percentile(np.abs(errors), 95)),
            'bias_m_s': float(np.mean(errors))}


def evaluate(directory, result_dir, observations):
    manifest = json.loads((directory / 'capture.json').read_text())
    frames = {f['frame']: f for f in map(json.loads, (directory / 'frames.jsonl').read_text().splitlines())}
    truth = {f['frame']: f for f in map(json.loads, (directory / 'truth.jsonl').read_text().splitlines())}
    truth_positions = {(round(f['sim_time_s'], 7), v['actor_id']): v['xyz'][:2]
                       for f in truth.values() for v in f['vehicles']}
    vehicle_stats = defaultdict(lambda: {'visible_frames': 0, 'matched_frames': 0, 'valid_speed_frames': 0, 'track_ids': set()})
    last_actor = {}
    id_switches = 0
    unmatched = 0
    all_tracks = 0
    pairs = []
    unscored_frames = []
    for observed in observations:
        frame = frames[observed['frame']]
        actual = truth.get(observed['frame'])
        if actual is None:
            unscored_frames.append(observed['frame'])
            continue
        if abs(actual['sim_time_s'] - observed['sim_time_s']) > 1e-6:
            raise ValueError('Truth and observations are not time-aligned')
        projector = RoadProjector(manifest['width'], manifest['height'], manifest['fov_deg'],
                                   frame['camera_to_world'], manifest['road_plane'])
        visible = []
        for v in actual['vehicles']:
            pixels = [projector.world_to_pixel(p) for p in v['bbox_world']]
            if any(p is None for p in pixels):
                continue
            x1, y1 = np.min(pixels, axis=0)
            x2, y2 = np.max(pixels, axis=0)
            # Count fully in-view projected boxes. Occlusion is not inferred.
            if x1 < 2 or y1 < 2 or x2 > manifest['width']-2 or y2 > manifest['height']-2:
                continue
            if (x2-x1)*(y2-y1) < 16:
                continue
            visible.append({**v, 'image_bbox': [x1, y1, x2, y2]})
            vehicle_stats[v['actor_id']]['visible_frames'] += 1
        matches = associate(observed['tracks'], visible)
        all_tracks += len(observed['tracks'])
        unmatched += len(observed['tracks']) - len(matches)
        for ti, vi in matches:
            track, v = observed['tracks'][ti], visible[vi]
            actor_id, track_id = v['actor_id'], track['track_id']
            stats = vehicle_stats[actor_id]
            stats['matched_frames'] += 1
            stats['track_ids'].add(track_id)
            if track_id in last_actor and last_actor[track_id] != actor_id:
                id_switches += 1
            last_actor[track_id] = actor_id
            row = {'frame': observed['frame'], 'sim_time_s': observed['sim_time_s'],
                'elapsed_s': observed['elapsed_s'], 'actor_id': actor_id, 'track_id': track_id,
                'status': track['status'], 'speed_m_s': track['speed_m_s'],
                'truth_current_m_s': v['speed_m_s'], 'error_current_m_s': None,
                'truth_window_m_s': None, 'error_window_m_s': None,
                'position_error_m': float(np.linalg.norm(np.asarray(track['world_xy_m']) - v['xyz'][:2]))}
            if track['status'] == 'valid':
                stats['valid_speed_frames'] += 1
                row['error_current_m_s'] = track['speed_m_s'] - v['speed_m_s']
                times = track.get('history_times_s', [])
                keys = [(round(t, 7), actor_id) for t in times]
                if len(keys) >= 2 and all(k in truth_positions for k in keys):
                    velocity, _ = fit_velocity([(t, truth_positions[k]) for t, k in zip(times, keys)])
                    row['truth_window_m_s'] = float(np.linalg.norm(velocity))
                    row['error_window_m_s'] = track['speed_m_s'] - row['truth_window_m_s']
            pairs.append(row)
    per_vehicle = []
    for actor_id, stats in sorted(vehicle_stats.items()):
        rows = [p for p in pairs if p['actor_id'] == actor_id]
        per_vehicle.append({'actor_id': actor_id, **{k:v for k,v in stats.items() if k != 'track_ids'},
            'track_ids': sorted(stats['track_ids']),
            'tracking_coverage': stats['matched_frames']/stats['visible_frames'],
            'speed_coverage': stats['valid_speed_frames']/stats['visible_frames'],
            'current': error_stats(rows, 'error_current_m_s'),
            'window': error_stats(rows, 'error_window_m_s')})
    visible_count = sum(v['visible_frames'] for v in per_vehicle)
    valid = [r for r in pairs if r['status'] == 'valid']
    overall = {'frames': len(observations), 'frames_without_truth': unscored_frames, 'vehicles_in_view': len(per_vehicle),
        'visible_vehicle_frames': visible_count, 'matched_vehicle_frames': len(pairs),
        'valid_speed_samples': len(valid),
        'tracking_coverage': len(pairs)/visible_count if visible_count else 0,
        'speed_coverage': len(valid)/visible_count if visible_count else 0,
        'unmatched_visual_track_samples': unmatched, 'visual_track_samples': all_tracks,
        'track_to_actor_switches': id_switches,
        'vehicle_track_fragmentations': sum(max(0, len(v['track_ids'])-1) for v in per_vehicle),
        'current': error_stats(pairs, 'error_current_m_s'),
        'window': error_stats(pairs, 'error_window_m_s'),
        'moving_current': error_stats([r for r in pairs if r['truth_current_m_s'] >= 1], 'error_current_m_s'),
        'stopped_current': error_stats([r for r in pairs if r['truth_current_m_s'] < .2], 'error_current_m_s')}
    # Explicit finite-sequence quality gates, independent of detector confidence.
    gates = {'enough_moving_samples': overall['moving_current']['samples'] >= 30,
             'tracking_coverage_at_least_80pct': overall['tracking_coverage'] >= .8,
             'current_mae_at_most_1m_s': overall['current']['mae_m_s'] is not None and overall['current']['mae_m_s'] <= 1,
             'current_p95_at_most_2_5m_s': overall['current']['p95_abs_m_s'] is not None and overall['current']['p95_abs_m_s'] <= 2.5,
             'no_cross_vehicle_track_switch': id_switches == 0,
             'no_vehicle_track_fragmentation': overall['vehicle_track_fragmentations'] == 0,
             'every_in_view_vehicle_has_speed': bool(per_vehicle) and all(v['valid_speed_frames'] > 0 for v in per_vehicle)}
    request = json.loads((result_dir / 'request.json').read_text())
    provenance = request.get('training_provenance')
    if provenance:
        gates['independent_training_capture_and_seed'] = (
            str(directory.resolve()) != provenance.get('training_capture')
            and manifest['seed'] != provenance.get('seed'))
    report = {'speed_estimator': request.get('speed_estimator','regression'), 'capture_status': manifest['status'], 'overall': overall, 'per_vehicle': per_vehicle, 'quality_gates': gates,
        'quality_passed': all(gates.values()),
        'scope': 'Finite hover sequence; geometric in-view coverage, not occlusion-aware detection recall. '
                 'Window speed is a least-squares estimate over trailing positions; current error includes its lag. '
                 'Ground-truth association uses one-to-one projected-box IoU >= 0.1 only after inference.'}
    (result_dir / 'metrics.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    with (result_dir / 'SPEED_SAMPLES.csv').open('w') as f:
        fields = list(pairs[0]) if pairs else ['frame', 'sim_time_s', 'actor_id', 'track_id', 'status', 'speed_m_s', 'truth_current_m_s', 'error_current_m_s']
        writer = csv.DictWriter(f, fieldnames=fields); writer.writeheader(); writer.writerows(pairs)
    flattened = [{**{k:v for k,v in r.items() if k not in {'current', 'window'}},
                  'current_mae_m_s': r['current']['mae_m_s'], 'current_p95_m_s': r['current']['p95_abs_m_s'],
                  'window_mae_m_s': r['window']['mae_m_s']} for r in per_vehicle]
    with (result_dir / 'PER_VEHICLE_SPEED.csv').open('w') as f:
        fields = list(flattened[0]) if flattened else ['actor_id', 'visible_frames', 'matched_frames', 'valid_speed_frames', 'track_ids', 'tracking_coverage', 'speed_coverage', 'current_mae_m_s', 'current_p95_m_s', 'window_mae_m_s']
        writer = csv.DictWriter(f, fieldnames=fields); writer.writeheader(); writer.writerows(flattened)
    return report


def write_report(directory, result_dir, report):
    overall = report['overall']
    def number(value):
        return '—' if value is None else f'{value:.3f}'
    lines = ['# 无人机悬停视觉测速', '', f'原始采集：`{directory}`', '', f"测速方法：{report.get('speed_estimator','regression')}；卡尔曼输出为当前状态估计，不计算窗口拟合真值误差。", '',
        f'有限序列质量检查：{"通过" if report["quality_passed"] else "未通过（查看 metrics.json）"}。', '',
        f'共 {overall["frames"]} 帧、{overall["vehicles_in_view"]} 辆进入视野的车，'
        f'{overall["valid_speed_samples"]} 个有效测速样本。', '',
        f'跟踪覆盖率 {overall["tracking_coverage"]:.1%}；测速覆盖率 {overall["speed_coverage"]:.1%}（包含暖机期）。', '',
        f'对当前真值：MAE {number(overall["current"]["mae_m_s"])} m/s，'
        f'绝对误差 P95 {number(overall["current"]["p95_abs_m_s"])} m/s。', '',
        f'对相同时间窗口真值：MAE {number(overall["window"]["mae_m_s"])} m/s。', '',
        f'视觉轨迹串车次数 {overall["track_to_actor_switches"]}；轨迹碎片数 {overall["vehicle_track_fragmentations"]}。', '',
        '| CARLA 车辆（仅评估） | 视觉 ID | 跟踪覆盖率 | 测速覆盖率 | 当前 MAE m/s | 当前 P95 m/s |',
        '| --- | --- | ---: | ---: | ---: | ---: |']
    for row in report['per_vehicle']:
        lines.append(f'| {row["actor_id"]} | {row["track_ids"]} | {row["tracking_coverage"]:.1%} | '
                     f'{row["speed_coverage"]:.1%} | {number(row["current"]["mae_m_s"])} | {number(row["current"]["p95_abs_m_s"])} |')
    lines += ['', '速度由 RGB 检测框中心的路面投影随仿真时间的变化估算。CARLA 车辆位置/速度仅在推理完成后用于评估。', '',
        '覆盖率分母是完整进入画面的真实车辆包围框，不判断建筑遮挡。漏检、暖机、失去跟踪时不填零速。', '',
        '适用范围：固定俯视相机、近似平面道路；车顶高度、框抖动、道路起伏会引入误差。'
        '窗口速度存在平滑延迟，不能解释为无延迟的瞬时速度。当前真值为水平速度。'
        '相机内外参由仿真提供，真实部署需要标定与姿态测量。', '',
        '文件：`VISUAL_SPEED.csv`、`annotated.mp4`、`preview.jpg`、`observations.jsonl`、`SPEED_SAMPLES.csv`、`PER_VEHICLE_SPEED.csv`、`metrics.json`。']
    if overall.get('frames_without_truth'):
        lines += ['', f"中断时有 {len(overall['frames_without_truth'])} 帧缺少完整真值记录，已从精度统计中排除；帧号见 metrics.json。"]
    (result_dir / 'REPORT.md').write_text('\n'.join(lines) + '\n')
    table = ''.join('<tr>' + ''.join(f'<td>{html.escape(str(value))}</td>' for value in
        [r['actor_id'], r['track_ids'], f'{r["tracking_coverage"]:.1%}', f'{r["speed_coverage"]:.1%}',
         number(r['current']['mae_m_s']), number(r['current']['p95_abs_m_s'])]) + '</tr>' for r in report['per_vehicle'])
    page = f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>无人机悬停视觉测速</title><style>body{{font-family:system-ui,sans-serif;max-width:1100px;margin:32px auto;padding:0 20px;background:#101820;color:#e6edf3}}video{{width:100%;max-height:70vh;background:black}}table{{border-collapse:collapse;width:100%}}td,th{{padding:12px;border-bottom:1px solid #3b4650;text-align:left}}a{{color:#79c5ff}}.stats{{padding:18px;background:#1c2c39;border-radius:10px;margin:20px 0}}p{{line-height:1.7}}</style>
<h1>无人机悬停 · 逐车视觉测速</h1><p>RGB → YOLO → ByteTrack → 路面投影 → 仿真时间测速</p>
<video controls preload="metadata" poster="preview.jpg" src="annotated.mp4"></video>
<div class="stats">{overall['vehicles_in_view']} 辆车 · {overall['valid_speed_samples']} 个测速样本 · 跟踪覆盖 {overall['tracking_coverage']:.1%}<br>
当前速度 MAE {number(overall['current']['mae_m_s'])} m/s · P95 {number(overall['current']['p95_abs_m_s'])} m/s<br>
有限序列质量检查：{'通过' if report['quality_passed'] else '未通过，请查看完整指标'}</div>
<table><thead><tr><th>车辆（评估）</th><th>视觉 ID</th><th>跟踪覆盖</th><th>测速覆盖</th><th>MAE m/s</th><th>P95 m/s</th></tr></thead><tbody>{table}</tbody></table>
<p>视频显示视觉轨迹 ID；车辆真实 ID 仅用于事后评估。测速方法：{html.escape(report.get('speed_estimator','regression'))}。拟合与滤波均可能产生响应滞后。漏检、遮挡和暖机期不填零速。覆盖率按完整进入画面的车辆计数，不判断遮挡。</p>
<p><a href="VISUAL_SPEED.csv">视觉测速 CSV</a> · <a href="PER_VEHICLE_SPEED.csv">逐车 CSV</a> · <a href="SPEED_SAMPLES.csv">逐样本 CSV</a> · <a href="metrics.json">全部指标</a> · <a href="REPORT.md">实验说明</a></p></html>'''
    if report.get('capture_status') != 'complete':
        page = page.replace('<div class="stats">', '<p>本报告分析中断采集已保存的帧；原采集未完成。缺失真值的帧不计入精度统计。</p><div class="stats">', 1)
    performance = result_dir / 'PERFORMANCE.json'
    if performance.exists():
        perf = json.loads(performance.read_text())
        summary = (f"在线实测：{perf['actual_output_fps']:.2f} FPS；"
            f"回调至发布平均 {perf['callback_to_publish_ms']['mean']:.1f} ms，"
            f"P95 {perf['callback_to_publish_ms']['p95']:.1f} ms；"
            f"含 tick/渲染等待平均 {perf['tick_to_publish_ms']['mean']:.1f} ms；"
            f"仿真/真实时间 {perf['simulation_realtime_factor']:.2f}×。")
        page = page.replace('<table>', '<p>'+summary+'</p><p>延迟不含浏览器绘制和测速窗口平滑。'
            '<a href="PERFORMANCE.json">性能统计</a> · <a href="TIMING.csv">逐帧耗时</a></p><table>', 1)
        with (result_dir / 'REPORT.md').open('a') as output:
            output.write('\n## 在线性能\n\n'+summary+'\n\n延迟不含浏览器绘制和测速窗口平滑。详见 PERFORMANCE.json 和 TIMING.csv。\n')
    if not (result_dir / 'annotated.mp4').exists():
        page = page.replace('<video controls preload="metadata" poster="preview.jpg" src="annotated.mp4"></video>',
            '<p>保存检测结果的跟踪重放；未重新运行仿真或测量在线帧率，本报告不生成录像。</p>')
        page = page.replace('<a href="VISUAL_SPEED.csv">视觉测速 CSV</a> · ', '')
        with (result_dir / 'REPORT.md').open('a') as output:
            output.write('\n本目录为保存检测结果的跟踪重放，不含新录像、preview.jpg 或 VISUAL_SPEED.csv；未重新测量在线性能。\n')
    (result_dir / 'REPORT.html').write_text(page)
