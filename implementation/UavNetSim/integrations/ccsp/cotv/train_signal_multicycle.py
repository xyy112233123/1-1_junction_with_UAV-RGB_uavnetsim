"""Multi-cycle signal PPO training and held-out, paired fixed-signal evaluation."""
import argparse
import json
import random
from statistics import mean
import subprocess
import sys
from pathlib import Path

import torch

from .compare_signal import compare
from .signal_env import SignalEnv
from .train_signal_ppo import ActorCritic, ppo_update, rollout


def save(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n')


def checked(result, label):
    if not result['audit_passed']:
        raise RuntimeError(f'{label} environment audit failed: {result["output"]}')
    return result


def fixed_episode(output, seconds, flow, seed, device):
    command = [sys.executable, '-m', 'cotv.run_carla', '--scenario', 'full',
        '--policy', 'idm', '--demand-mode', 'continuous', '--cav-ratio', '0',
        '--seconds', str(seconds), '--flow-veh-h-lane', str(flow),
        '--seed', str(seed), '--resolution', '1920', '--imgsz', '1920',
        '--device', device, '--output', str(output)]
    with (output.parent/'fixed_runs.log').open('a') as log:
        subprocess.run(command, check=True, stdout=log, stderr=subprocess.STDOUT,
                       cwd=Path(__file__).resolve().parent.parent)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--validation-summary', type=Path, required=True,
                        help='Passed 1800 s environment validation_summary.json')
    parser.add_argument('--seconds', type=float, default=1800.)
    parser.add_argument('--flows', type=float, nargs='+', default=[10., 30.])
    parser.add_argument('--train-seeds', type=int, nargs='+', default=[1101, 1102])
    parser.add_argument('--validation-seeds', type=int, nargs='+', default=[1201])
    parser.add_argument('--test-seeds', type=int, nargs='+', default=[1301, 1302])
    parser.add_argument('--device', default='0')
    parser.add_argument('--resume', action='store_true',
                        help='Resume completed episodes and PPO updates in an existing output directory')
    args = parser.parse_args()
    groups = [args.train_seeds, args.validation_seeds, args.test_seeds]
    if args.seconds < 1800 or len(args.flows) < 2 or any(rate <= 0 for rate in args.flows):
        parser.error('Use at least 1800 seconds and two positive flow rates')
    if any(not group or len(set(group)) != len(group) for group in groups) or len(
            set().union(*map(set, groups))) != sum(map(len, groups)):
        parser.error('Training, validation, and final test seeds must be disjoint')
    if args.output.exists() != args.resume:
        parser.error('Use a new output directory, or --resume with an existing one')
    prerequisite = json.loads(args.validation_summary.read_text())
    if not prerequisite['passed'] or prerequisite['results'][0]['metrics']['cycle_wraps'] < 2:
        parser.error('Multi-cycle environment validation has not passed')

    args.output.mkdir(parents=True, exist_ok=True)
    random.seed(353)
    torch.manual_seed(353)
    torch.set_num_threads(1)
    model = ActorCritic()
    optimizer = torch.optim.Adam(model.parameters(), lr=3e-4)
    settings = dict(seconds=args.seconds, flows=args.flows, train_seeds=args.train_seeds,
                    validation_seeds=args.validation_seeds, test_seeds=args.test_seeds,
                    camera_resolution_px=1920, detector_imgsz=1920,
                    observation_m=45, selection_m=40, all_red_s=29,
                    continuous_spawn_clearance_m=8,
                    merge_time_slot_s=dict(primary_cutoff=8, secondary_release=13),
                    device=args.device, validation_summary=str(args.validation_summary))
    summary_path = args.output/'summary.json'
    if args.resume:
        summary = json.loads(summary_path.read_text())
        if summary['settings'] != settings:
            parser.error('Resume settings differ from the original run')
        completed_training = len(summary['training'])
        if completed_training:
            state = torch.load(args.output/f'training_state_{completed_training:03d}.pt',
                               map_location='cpu', weights_only=False)
            model.load_state_dict(state['model'])
            optimizer.load_state_dict(state['optimizer'])
            torch.set_rng_state(state['torch_rng'])
        if summary.get('status') == 'complete':
            print(json.dumps(dict(status='complete', checkpoint=summary['checkpoint'],
                                  paired_tests=len(summary['final_test']))), flush=True)
            return
    else:
        summary = dict(settings=settings, training=[], validation=[], final_test=[],
                       status='running')
        save(summary_path, summary)
    with SignalEnv(args.output/'ppo_episodes', seconds=args.seconds,
                   resolution=1920, imgsz=1920, device=args.device,
                   signal_policy_label='ppo') as env:
        if args.resume:
            env.episode = max((int(path.name.split('_')[1]) for path in
                               (args.output/'ppo_episodes').glob('episode_*_seed_*')), default=0)
        training_index = 0
        for seed in args.train_seeds:
            for flow in args.flows:
                if training_index < len(summary['training']):
                    previous = summary['training'][training_index]
                    if (previous['seed'], previous['flow_veh_h_lane']) != (seed, flow):
                        raise RuntimeError('Saved training order differs from requested seeds and flows')
                    training_index += 1
                    continue
                trajectory, bootstrap, result = rollout(env, model, seed, True, flow)
                checked(result, 'Training')
                result['update'] = ppo_update(model, optimizer, trajectory, bootstrap)
                if result['update']['parameter_delta'] <= 0:
                    raise RuntimeError('PPO parameters did not update')
                training_index += 1
                torch.save(dict(model=model.state_dict(), optimizer=optimizer.state_dict(),
                                torch_rng=torch.get_rng_state()),
                           args.output/f'training_state_{training_index:03d}.pt')
                summary['training'].append(result)
                save(summary_path, summary)

        checkpoint = args.output/'signal_ppo.pt'
        torch.save(dict(model=model.state_dict(), observation_size=env.observation_size,
                        settings=settings), checkpoint)
        loaded = torch.load(checkpoint, map_location='cpu', weights_only=False)
        evaluation_model = ActorCritic(loaded['observation_size'])
        evaluation_model.load_state_dict(loaded['model'])
        evaluation_model.eval()
        summary['checkpoint'] = str(checkpoint)
        for seed in args.validation_seeds:
            for flow in args.flows:
                if any(row['seed'] == seed and row['flow_veh_h_lane'] == flow
                       for row in summary['validation']):
                    continue
                _, _, result = rollout(env, evaluation_model, seed, False, flow)
                summary['validation'].append(checked(result, 'Validation'))
                save(summary_path, summary)

        for seed in args.test_seeds:
            for flow in args.flows:
                if any(row['seed'] == seed and row['flow_veh_h_lane'] == flow
                       for row in summary['final_test']):
                    continue
                ppo = None
                if args.resume:
                    # A crash after both episodes finish but before summary
                    # persistence must not consume another CARLA run.
                    for previous in sorted((args.output/'ppo_episodes').glob(
                            f'episode_*_seed_{seed}'), reverse=True):
                        manifest_path = previous/'manifest.json'
                        audit_path = previous/'audit.json'
                        if not manifest_path.exists() or not audit_path.exists():
                            continue
                        manifest = json.loads(manifest_path.read_text())
                        report = json.loads(audit_path.read_text())
                        if (manifest.get('status') == 'complete'
                                and manifest.get('seed') == seed
                                and manifest.get('flow_veh_h_lane') == flow
                                and manifest.get('signal_control') == 'ppo_actions'
                                and report.get('passed')):
                            ppo = dict(output=str(previous), audit_passed=True)
                            break
                if ppo is None:
                    _, _, ppo = rollout(env, evaluation_model, seed, False, flow)
                checked(ppo, 'Final test')
                fixed_output = args.output/'fixed_episodes'/f'seed_{seed}_flow_{flow:g}'
                fixed_output.parent.mkdir(exist_ok=True)
                if not fixed_output.exists():
                    fixed_episode(fixed_output, args.seconds, flow, seed, args.device)
                elif json.loads((fixed_output/'manifest.json').read_text())['status'] != 'complete':
                    fixed_output = fixed_output.with_name(fixed_output.name+'_retry')
                    fixed_episode(fixed_output, args.seconds, flow, seed, args.device)
                comparison = compare(fixed_output, ppo['output'])
                save(Path(ppo['output'])/'fixed_comparison.json', comparison)
                if not comparison['passed']:
                    raise RuntimeError(f'Paired comparison failed: {ppo["output"]}')
                summary['final_test'].append(dict(seed=seed, flow_veh_h_lane=flow,
                    fixed_output=str(fixed_output), ppo_output=ppo['output'],
                    conditions=comparison['conditions'], fixed=comparison['fixed'],
                    ppo=comparison['ppo'], delta_ppo_minus_fixed=comparison['delta_ppo_minus_fixed']))
                save(summary_path, summary)
    summary['mean_delta_by_flow'] = {}
    for flow in args.flows:
        rows = [row for row in summary['final_test'] if row['flow_veh_h_lane'] == flow]
        summary['mean_delta_by_flow'][str(flow)] = {
            key: mean(row['delta_ppo_minus_fixed'][key] for row in rows)
            for key in rows[0]['delta_ppo_minus_fixed']}
    summary['status'] = 'complete'
    save(summary_path, summary)
    print(json.dumps(dict(status=summary['status'], checkpoint=summary['checkpoint'],
                          paired_tests=len(summary['final_test']))), flush=True)


if __name__ == '__main__':
    main()
