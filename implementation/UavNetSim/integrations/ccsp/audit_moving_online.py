"""Moving UAV acceptance: inherited online gates plus physical excitation and pose ablation."""
import argparse
import json
from pathlib import Path
import numpy as np
from audit_hover_online import audit, records


def motion_metrics(frames):
    poses=np.asarray([f['camera_to_world'] for f in frames],dtype=float)
    times=np.asarray([f['sim_time_s'] for f in frames])
    dt=np.diff(times);xyz=poses[:,:3,3]
    distances=np.linalg.norm(np.diff(xyz[:,:2],axis=0),axis=1)
    speed=distances/dt
    rotations=poses[:,:3,:3]
    rigid=np.isfinite(poses).all() and np.allclose(poses[:,3,:],[0,0,0,1]) and np.allclose(np.transpose(rotations,(0,2,1))@rotations,np.eye(3),atol=1e-5) and np.allclose(np.linalg.det(rotations),1,atol=1e-5)
    angle=np.rad2deg(np.arccos(np.clip((np.trace(np.transpose(rotations[:1],(0,2,1))@rotations,axis1=1,axis2=2)-1)/2,-1,1)))
    return {'finite_rigid_camera_poses':bool(rigid),'horizontal_path_m':float(distances.sum()),
        'x_span_m':float(np.ptp(xyz[:,0])),'y_span_m':float(np.ptp(xyz[:,1])),
        'altitude_span_m':float(np.ptp(xyz[:,2])),
        'max_horizontal_offset_m':float(np.linalg.norm(xyz[:,:2]-xyz[0,:2],axis=1).max()),
        'max_relative_rotation_deg':float(angle.max()),
        'speed_mean_m_s':float(distances.sum()/dt.sum()),'speed_p95_m_s':float(np.percentile(speed,95)),'speed_max_m_s':float(speed.max()),
        'fraction_time_speed_above_0_2':float(dt[speed>.2].sum()/dt.sum())}


def validate(capture, comparison):
    base=audit(capture);manifest=json.loads((capture/'capture.json').read_text())
    m=motion_metrics(records(capture/'frames.jsonl'))
    c=json.loads((comparison/'COMPARISON.json').read_text());rep=c['online_reproduction']
    a=c['methods']['pose_compensated']['paired_current'];b=c['methods']['fixed_initial_pose']['paired_current']
    gates={**base['gates'],
        'physical_patrol_profile':manifest['flight_profile']=='patrol',
        'finite_rigid_camera_poses':m['finite_rigid_camera_poses'],
        'two_dimensional_motion_at_least_10m_each_axis':min(m['x_span_m'],m['y_span_m'])>=10,
        'horizontal_path_at_least_75m':m['horizontal_path_m']>=75,
        'moving_at_least_70_percent_time':m['fraction_time_speed_above_0_2']>=.7,
        'at_least_four_reached_waypoints':manifest['reached_waypoints']>=4,
        'flight_within_envelope':m['max_horizontal_offset_m']<=manifest['motion_config']['radius_m']+5 and m['altitude_span_m']<=3 and m['max_relative_rotation_deg']<=15,
        'replay_reproduces_online':rep['statuses_equal'] and rep['max_speed_difference_m_s'] is not None and rep['max_speed_difference_m_s']<1e-8,
        'paired_samples_sufficient':a['stopped']['samples']>=100 and a['moving']['samples']>=100,
        'compensated_stopped_mae_at_most_0_2':a['stopped']['mae_m_s']<=.2,
        'compensated_moving_mae_at_most_1':a['moving']['mae_m_s']<=1,
        'stopped_mae_reduced_at_least_half':c['stopped_mae_reduction_fraction']>=.5,
        'compensated_overall_better_than_fixed':a['all']['mae_m_s']<b['all']['mae_m_s']}
    result={'passed':all(gates.values()),'gates':gates,'motion':m,'online':base,'comparison':c,
        'scope':'One 50-car 300-second low-speed physical patrol, ideal simulator camera poses and surveyed static road plane; no real GNSS/IMU noise or general moving-UAV robustness claim.'}
    (capture/'MOVING_ACCEPTANCE.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'passed':result['passed'],'failed':[k for k,v in gates.items() if not v],'motion':m},indent=2));return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture',type=Path,required=True);p.add_argument('--comparison',type=Path,required=True)
    a=p.parse_args();validate(a.capture,a.comparison)
