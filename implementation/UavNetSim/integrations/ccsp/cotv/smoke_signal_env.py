"""Two reset/step episodes checking signal action, masks, cleanup and reward."""
import argparse
import json
from pathlib import Path

from .audit_training import audit
from .signal_env import SignalEnv


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=12.)
    parser.add_argument('--resolution', type=int, default=1920)
    parser.add_argument('--imgsz', type=int, default=1920)
    parser.add_argument('--device', default='0')
    args = parser.parse_args()
    if args.output.exists():
        parser.error('Output directory must be new')
    results = []
    with SignalEnv(args.output, seconds=args.seconds, flow_veh_h_lane=120.,
                   resolution=args.resolution, imgsz=args.imgsz, device=args.device,
                   inject_faults=True) as env:
        for requested_action in (0, 1):
            observation, reset = env.reset(seed=711)
            initial_mask = observation[-1]
            rewards = []
            masks = []
            done = False
            while not done:
                observation, reward, done, info = env.step(requested_action)
                rewards.append(reward)
                masks.append(observation[-1])
            env.close()
            report = audit(reset['output'])
            manifest = json.loads(Path(reset['output'], 'manifest.json').read_text())
            results.append(dict(action=requested_action, initial_mask=initial_mask,
                observed_masks=masks, reward_sum=sum(rewards),
                reported_reward=info['episode_reward'],
                final_stage=info['phase']['stage'],
                manifest_status=manifest['status'],
                cleanup_errors=manifest['cleanup_errors'], audit=report))
    result = dict(results=results,
        passed=(results[0]['final_stage'] == 'Green' and
                results[1]['final_stage'] in ('Yellow', 'AllRed') and
                all(row['audit']['passed'] and row['manifest_status'] == 'complete'
                    and not row['cleanup_errors'] and
                    abs(row['reward_sum']-row['reported_reward']) < 1e-8
                    and 0. in row['observed_masks'] and 1. in row['observed_masks']
                    for row in results)))
    (args.output/'smoke_summary.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(dict(passed=result['passed'], results=[
        {key: row[key] for key in ('action','final_stage','reward_sum','manifest_status')}
        for row in results]), indent=2))
    if not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
