"""Frozen manual acceptance gates: common online quality, controls and pose ablation."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from audit_hover_online import audit, records
from audit_moving_online import motion_metrics
from hover_manual import flight_telemetry


def validate(capture, comparison):
    base=audit(capture)
    frames=records(capture/'frames.jsonl')
    manifest=json.loads((capture/'capture.json').read_text())
    request=json.loads((capture/'vision/request.json').read_text())
    cleanup=json.loads((capture/'INDEPENDENT_CLEANUP.json').read_text())
    m=motion_metrics(frames)
    commands=np.asarray([f['manual_command']['velocity_ned'] for f in frames])
    yaw=np.asarray([f['manual_command']['yaw_deg'] for f in frames])
    directions={f'{axis}{sign}':int(np.sum(commands[:,i]*sign>.1))
                for i,axis in enumerate('xyz') for sign in (-1,1)}
    cfg=manifest['motion_config']
    input_failed=[f for f in frames if f['manual_command']['input_status']!='ready']
    telemetry_ok=True
    for i,f in enumerate(frames):
        expected=flight_telemetry(f['camera_to_world'],manifest['road_plane'],f['sim_time_s'],frames[i-1] if i else None)
        telemetry_ok &= f.get('flight_telemetry')==expected
    c=json.loads((comparison/'COMPARISON.json').read_text())
    rep=c['online_reproduction'];a=c['methods']['pose_compensated']['paired_current'];b=c['methods']['fixed_initial_pose']['paired_current']
    gates={**base['gates'],
        'manual_physical_flight':manifest['flight_profile']=='manual',
        'finite_rigid_camera_poses':m['finite_rigid_camera_poses'],
        'horizontal_path_at_least_75m':m['horizontal_path_m']>=75,
        'expanded_horizontal_range_exercised':max(np.linalg.norm(np.asarray(f['camera_to_world'])[:2,3]-np.asarray(frames[0]['camera_to_world'])[:2,3]) for f in frames)>25,
        'expanded_height_range_exercised':max(abs(np.asarray(f['camera_to_world'])[2,3]-np.asarray(frames[0]['camera_to_world'])[2,3]) for f in frames)>10,
        'xy_span_at_least_5m_each':min(m['x_span_m'],m['y_span_m'])>=5,
        'moving_at_least_half_time':m['fraction_time_speed_above_0_2']>=.5,
        'altitude_span_at_least_1m':m['altitude_span_m']>=1,
        'all_six_directions_exercised':all(v>=10 for v in directions.values()),
        'yaw_change_at_least_2deg':float(np.ptp(yaw))>=2,
        'all_frames_inside_measurement_envelope':all(f['measurement_status']=='valid' for f in frames),
        'total_command_speed_capped':float(np.max(np.linalg.norm(commands,axis=1)))<=cfg['speed_limit_m_s']+1e-9,
        'vertical_command_speed_capped':float(np.max(np.abs(commands[:,2])))<=cfg['vertical_speed_limit_m_s']+1e-9,
        'yaw_rate_capped':bool(np.all(np.abs(np.diff(yaw))<=1.5+1e-9)),
        'release_zero_last_20_frames':bool(np.all(commands[-20:]==0)),
        'unavailable_input_sends_zero':all(not any(f['manual_command']['velocity_ned']) for f in input_failed),
        'flight_telemetry_reproduced':bool(telemetry_ok),
        'source_hashes_match':all(hashlib.sha256((Path(__file__).parent/name).read_bytes()).hexdigest()==v for name,v in request['source_sha256'].items()),
        'independent_cleanup':cleanup=={'vehicles':0,'rgb_cameras':0,'synchronous_mode':False,'fixed_delta_seconds':None,'api_control':False},
        'replay_reproduces_online':rep['statuses_equal'] and rep['max_speed_difference_m_s'] is not None and rep['max_speed_difference_m_s']<1e-8,
        'paired_samples_sufficient':min(a['stopped']['samples'],a['moving']['samples'])>=100,
        'compensated_stopped_mae_at_most_0_2':a['stopped']['mae_m_s']<=.2,
        'compensated_moving_mae_at_most_1':a['moving']['mae_m_s']<=1,
        'stopped_mae_reduced_at_least_half':c['stopped_mae_reduction_fraction']>=.5,
        'compensated_overall_better_than_fixed':a['all']['mae_m_s']<b['all']['mae_m_s']}
    result={'passed':all(gates.values()),'gates':{k:bool(v) for k,v in gates.items()},
        'motion':m,'directions':directions,'yaw_span_deg':float(np.ptp(yaw)),
        'input_unavailable_frames':len(input_failed),'online':base,'comparison':c,'independent_cleanup':cleanup,
        'scope':'50 cars, 300 simulation seconds, scripted native GUI key/mouse events in manual mode; ideal simulator poses, current road and model. Not human usability, GUI rendering FPS or arbitrary flight validation.'}
    (capture/'MANUAL_ACCEPTANCE.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'passed':result['passed'],'failed':[k for k,v in gates.items() if not v],'motion':m},indent=2))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture',required=True,type=Path)
    p.add_argument('--comparison',required=True,type=Path)
    a=p.parse_args();r=validate(a.capture,a.comparison)
    raise SystemExit(0 if r['passed'] else 1)
