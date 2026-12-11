#!/usr/bin/env python3
"""Require the complete stage-two matrix and coverage, not just passing partial cases."""
import argparse
import json
from pathlib import Path
from audit_direct import write_report
from audit_benchmark import audit as audit_benchmark


def check(root):
    root=root.resolve();report=write_report(root);cases=report['cases'];errors=[]
    if not report['passed']:errors.append('Business-message audit failed')
    for cars,seconds,outage,recycle_count in [(3,20,None,0),(3,60,[20,28],3),(6,30,None,0),(6,90,[30,40],4)]:
        matches=[c for c in cases if c['cars']==cars and c['seconds']==seconds and c['outage']==outage]
        if not matches:
            errors.append(f'Missing required {cars}-car {seconds}s case');continue
        if not any(c['peak_active']==cars and c['peak_simultaneous_reports']==cars and c['scheduled_departures']>=recycle_count for c in matches):
            errors.append(f'Missing concurrency/lifecycle coverage: {cars} cars {seconds}s')
    legacy=[{'case':c['case'],'message_ids':c['legacy_missing_envelopes']} for c in cases if c['legacy_missing_envelopes']]
    queue_fix_verified=any(c['producer_queue_logging'] and not c['legacy_missing_envelopes'] and any(v['cancelled_before_broker'] for v in c['vehicles']) for c in cases)
    if legacy and not queue_fix_verified:errors.append('Legacy queue log gap requires an actual fixed-code cancellation regression')
    integrity=[]
    for request in sorted(root.rglob('request.json')):
        if 'cars' not in json.loads(request.read_text()):continue
        result=audit_benchmark(request.parent);integrity.append({'directory':str(request.parent),'passed':result['passed']})
        if not result['passed']:errors.append('Frame/radio/cleanup audit failed: '+str(request.parent))
    geometry_path=root/'GEOMETRY.json'
    geometry=json.loads(geometry_path.read_text()) if geometry_path.exists() else {}
    if not geometry.get('blocked_total') or not geometry.get('LOS_total'):errors.append('Missing actual mesh-blocked and LOS coverage')
    geometry_cases={str((root/c['case']).resolve()) for c in geometry.get('cases',[])}
    if geometry_cases!={str(Path(c['case']).resolve()) for c in cases}:errors.append('Geometry report does not cover all finished cases')
    distances=[v for c in cases for v in c['vehicles'] if v['distance_min_m'] is not None]
    span=max((v['distance_max_m'] for v in distances),default=0)-min((v['distance_min_m'] for v in distances),default=0)
    if span<30:errors.append('Insufficient distance variation (<30 m)')
    restoration=[]
    for path in root.rglob('drone_placement.json'):
        data=json.loads(path.read_text());ok=data.get('restore_error_m',float('inf'))<=2
        restoration.append({'path':str(path),'passed':ok,'restore_error_m':data.get('restore_error_m')})
        if not ok:errors.append('Drone pose not restored: '+str(path))
    data={'passed':not errors,'errors':errors,'case_count':len(cases),'frame_radio_cleanup':integrity,
          'legacy_queue_log_gaps':legacy,'queue_logging_fix_regression_passed':queue_fix_verified,
          'geometry_blocked':geometry.get('blocked_total',0),'geometry_LOS':geometry.get('LOS_total',0),
          'distance_span_m':round(span,2),'drone_restoration':restoration,
          'sent':sum(c['sent'] for c in cases),'received':sum(c['received'] for c in cases),'ack':sum(c['ack'] for c in cases),
          'scope':'Finite recorded matrix and mesh/distance coverage. Run test_direct_stability.py separately for injected wrong/duplicate/stale envelopes.'}
    (root/'ACCEPTANCE.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    return data

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('root',type=Path);args=p.parse_args()
    result=check(args.root);print(json.dumps(result,ensure_ascii=False,indent=2));raise SystemExit(0 if result['passed'] else 1)
