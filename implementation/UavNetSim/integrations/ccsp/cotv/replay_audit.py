"""Replay saved vision output through the control field adapter; no actor truth.

Example: python3 -m cotv.replay_audit /path/to/capture
"""
import argparse
import json
from collections import Counter
from pathlib import Path

from .map_adapter import load_lanes
from .observation_adapter import ObservationAdapter, covered_lanes


def audit(capture, config, xodr):
    from hover_speed import RoadProjector
    lanes = load_lanes(config, xodr)
    manifest = json.loads((capture / 'capture.json').read_text())
    adapter = ObservationAdapter(lanes)
    observations = capture / 'vision' / 'observations.jsonl'
    frames = capture / 'frames.jsonl'
    totals = Counter()
    samples = []
    with observations.open() as observed, frames.open() as source:
        for observation_line, frame_line in zip(observed, source, strict=True):
            item, frame = json.loads(observation_line), json.loads(frame_line)
            if item['frame'] != frame['frame'] or abs(item['sim_time_s']-frame['sim_time_s']) > 1e-5:
                raise ValueError('Vision/source frame misalignment')
            projector = RoadProjector(manifest['width'], manifest['height'], manifest['fov_deg'],
                                      frame['camera_to_world'], manifest['road_plane'])
            coverage = covered_lanes(lanes, projector, manifest['road_plane'])
            state = adapter.update(item['sim_time_s'], item['tracks'], coverage=coverage,
                measurement_valid=item.get('measurement_status', 'valid') == 'valid')
            totals['frames'] += 1
            totals['fully_visible_lane_frames'] += sum(row['coverage_valid'] for row in state['lanes'])
            totals['tracks'] += len(state['vehicles'])
            totals['lane_matched_tracks'] += sum(row['lane_valid'] for row in state['vehicles'])
            totals['valid_speeds'] += sum(row['speed_valid'] for row in state['vehicles'])
            totals['valid_accelerations'] += sum(row['acceleration_valid'] for row in state['vehicles'])
            totals['valid_net_gaps'] += sum(row['net_gap_valid'] for row in state['vehicles'])
            if len(samples) < 3 and state['vehicles']:
                samples.append(state)
    return dict(source=str(observations), counts=dict(totals), lane_keys=[lane.key for lane in lanes],
                samples=samples, identity_association='unavailable_in_recording',
                actual_control_executed=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--ccsp', type=Path, default=Path('/ssd/xyy/for_carla/custom_maps/ccsp'))
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = audit(args.capture, args.ccsp/'runtime/junction353.json',
                   args.ccsp/'source/baidutest2test.xodr')
    payload = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(payload + '\n')
    else:
        print(payload)


if __name__ == '__main__':
    main()
