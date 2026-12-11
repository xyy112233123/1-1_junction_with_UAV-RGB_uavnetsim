"""Re-run tracking on saved YOLO detections, without detector or simulator changes."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import cv2

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'artifacts/vision-deps'))
from hover_speed import DetectionTracker, RoadProjector, make_speed_estimator, add_speed_arguments, speed_config
from evaluate_hover_speed import evaluate, write_report


def replay(capture, source, output, mode='regression', position_std_m=.2, acceleration_std_m_s2=4.):
    manifest=json.loads((capture/'capture.json').read_text())
    frames={f['frame']:f for f in map(json.loads,(capture/'frames.jsonl').read_text().splitlines())}
    records=[json.loads(line) for line in (source/'observations.jsonl').read_text().splitlines()]
    request=json.loads((source/'request.json').read_text())
    output.mkdir(parents=True,exist_ok=False)
    request.update(speed_estimator=mode, position_std_m=position_std_m, acceleration_std_m_s2=acceleration_std_m_s2, mode='cached_detection_tracking_replay',source_observations=str(source/'observations.jsonl'),
                   tracking_source_sha256=hashlib.sha256(Path(__file__).with_name('hover_speed.py').read_bytes()).hexdigest())
    (output/'request.json').write_text(json.dumps(request,indent=2))
    tracker=DetectionTracker(stabilize_camera=manifest.get('flight_profile') in {'patrol','manual'})
    history=make_speed_estimator(mode,request['window_s'],position_std_m,acceleration_std_m_s2)
    observations=[]
    with (output/'observations.jsonl').open('w') as log:
        for record in records:
            frame=frames[record['frame']]
            projector=RoadProjector(manifest['width'],manifest['height'],manifest['fov_deg'],frame['camera_to_world'],manifest['road_plane'])
            image=cv2.imread(str(capture/frame['image']))
            if image is None:
                raise RuntimeError(f"Missing replay image: {frame['image']}")
            from hover_manual import track_frame
            _, tracks=track_frame(tracker,history,frame,projector,image,record['detections'])
            rows=history.update(record['sim_time_s'],tracks,projector)
            observed={**record,'tracks':rows}
            observations.append(observed)
            log.write(json.dumps(observed,allow_nan=False)+'\n')
    # Truth is read only after the causal tracking pass has finished.
    result=evaluate(capture,output,observations)
    write_report(capture,output,result)
    print(json.dumps(result['overall'],indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture',type=Path,required=True)
    parser.add_argument('--source',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    add_speed_arguments(parser)
    args=parser.parse_args()
    try:speed_config(args)
    except ValueError as exc:parser.error(str(exc))
    replay(args.capture,args.source,args.output,args.speed_estimator,args.kalman_position_std,args.kalman_acceleration_std)
