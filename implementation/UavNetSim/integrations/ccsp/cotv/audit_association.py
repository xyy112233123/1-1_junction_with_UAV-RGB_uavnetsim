"""Post-hoc identity audit. Truth here is evaluation input, never policy input."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path

from .association import CAVAssociator


def audit(capture, selected_actors=None):
    vision = capture/'vision'
    pairs = {}
    by_frame = {}
    counts = Counter()
    with (vision/'SPEED_SAMPLES.csv').open() as stream:
        for row in csv.DictReader(stream):
            frame, actor, track = map(int, (row['frame'], row['actor_id'], row['track_id']))
            pairs[(frame, track)] = actor
            by_frame.setdefault(frame, {})[track] = actor
            counts[actor] += 1
    if selected_actors is None:
        selected_actors = [counts.most_common(1)[0][0]]
    selected_actors = set(selected_actors)
    matcher = CAVAssociator()
    totals = Counter()
    with (vision/'observations.jsonl').open() as observations, (capture/'truth.jsonl').open() as truth:
        for visual_line, truth_line in zip(observations, truth, strict=True):
            visual, actual = json.loads(visual_line), json.loads(truth_line)
            if visual['frame'] != actual['frame']:
                raise ValueError('Unaligned vision/truth frames')
            beacons = [dict(logical_vehicle_id=f'cav_{v["actor_id"]}', seq=actual['frame'],
                            sample_sim_time_s=actual['sim_time_s'], self_xy_m=v['xyz'][:2])
                       for v in actual['vehicles'] if v['actor_id'] in selected_actors]
            result = matcher.update(visual['sim_time_s'], visual['tracks'], beacons)
            for track_id, identity in result.items():
                totals['confirmed'] += 1
                actor = pairs.get((visual['frame'], track_id))
                expected = int(identity['logical_vehicle_id'].split('_')[1])
                if actor is None:
                    totals['confirmed_without_truth_pair'] += 1
                elif actor != expected:
                    totals['wrong_identity'] += 1
            totals['frames'] += 1
            totals['selected_visible_pairs'] += sum(actor in selected_actors
                for actor in by_frame.get(visual['frame'], {}).values())
    return dict(selected_actors=sorted(selected_actors),
                counts={key: totals[key] for key in ('frames','selected_visible_pairs',
                    'confirmed','wrong_identity','confirmed_without_truth_pair')},
                method='same-frame CAV self-position; truth used only for post-hoc replay audit')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--actor', type=int, action='append')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = audit(args.capture, args.actor)
    payload = json.dumps(result, indent=2, ensure_ascii=False)
    if args.output:
        args.output.write_text(payload+'\n')
    else:
        print(payload)


if __name__ == '__main__':
    main()
