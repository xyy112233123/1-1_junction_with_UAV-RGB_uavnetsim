"""Validate a multi-cycle CARLA signal episode and one subsequent reset."""
import argparse
import json
from pathlib import Path

from .audit_training import audit
from .signal_env import SignalEnv


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=1800.)
    parser.add_argument('--flow-veh-h-lane', type=float, default=120.)
    parser.add_argument('--seed', type=int, default=801)
    args = parser.parse_args()
    if args.seconds < 1800 or args.output.exists():
        parser.error('Require at least 1800 seconds and a new output directory')
    results = []
    with SignalEnv(args.output, seconds=args.seconds,
                   flow_veh_h_lane=args.flow_veh_h_lane,
                   signal_policy_label='scripted_hold') as env:
        for seed in (args.seed, args.seed + 1):
            observation, initial = env.reset(seed)
            rewards = []
            done = False
            while not done:
                observation, reward, done, info = env.step(0)
                rewards.append(reward)
            env.close()
            report = audit(initial['output'])
            output = Path(initial['output'])
            (output/'audit.json').write_text(json.dumps(report, indent=2) + '\n')
            manifest = json.loads((output/'manifest.json').read_text())
            results.append(dict(seed=seed, output=str(output),
                reward_sum=sum(rewards), reported_reward=info['episode_reward'],
                audit_passed=report['passed'], checks=report['checks'],
                metrics=report['metrics'], cleanup_errors=manifest['cleanup_errors']))
            env.settings['seconds'] = 30.
    long = results[0]
    result = dict(passed=(all(row['audit_passed'] and not row['cleanup_errors']
                    and abs(row['reward_sum']-row['reported_reward']) < .001
                    for row in results)
                and len(long['metrics']['phase_indices']) == 12
                and long['metrics']['cycle_wraps'] >= 2
                and long['metrics']['pending_peak'] > 0), results=results)
    (args.output/'validation_summary.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(dict(passed=result['passed'], long_metrics={key:long['metrics'][key]
        for key in ('planned','spawned','completed','cycle_wraps','pending_peak',
                    'pending_waiting_vehicle_s','reward')}, second_reset_passed=results[1]['audit_passed']),
        indent=2), flush=True)
    if not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
